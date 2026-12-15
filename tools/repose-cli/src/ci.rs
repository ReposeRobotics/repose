//! Thin project launcher for customer-owned runners.
use serde::Deserialize;
use std::io::IsTerminal;
use std::{
    env, fs,
    io::{self, Write},
    path::Path,
    process::{Command, ExitCode},
};
use zeroize::Zeroizing;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Config {
    mode: String,
    #[serde(default)]
    policy: Option<String>,
    #[serde(default)]
    episodes: Option<u64>,
    #[serde(default)]
    args: Vec<String>,
}

fn init() -> io::Result<()> {
    let workflow = ".github/workflows/repose-gate.yml";
    let config = ".repose/ci.toml";
    let template = r#"# A fresh 'repose new' project has a signed bundle but no policy adapter.
mode = "bundle"
# For simulation, replace the mode above with "policy" or "planner".
# Set REPOSE_CI_GATE to the absolute path of your trusted project gate binary.
# args = ["--episodes", "200"]
"#;
    for (name, bytes) in [
        (config, template.as_bytes()),
        (
            workflow,
            include_bytes!("../templates/repose-gate.yml").as_slice(),
        ),
    ] {
        let created = crate::cra::write_new(Path::new("."), name, bytes)?;
        println!("{} {name}", if created { "Created" } else { "Kept" });
    }
    Ok(())
}

fn credentials() -> io::Result<std::path::PathBuf> {
    Ok(std::path::PathBuf::from(
        env::var_os("HOME").ok_or_else(|| io::Error::other("HOME is unset"))?,
    )
    .join(".config/repose/ci.key"))
}

fn check_key(key: &str) -> io::Result<()> {
    if !key.strip_prefix("rci_").is_some_and(|s| {
        s.len() == 64
            && s.bytes()
                .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
    }) {
        return Err(io::Error::other(
            "expected a Repose CI license key (rci_ plus 64 lowercase hex characters)",
        ));
    }
    Ok(())
}

fn login() -> io::Result<()> {
    let input = Zeroizing::new(if io::stdin().is_terminal() {
        rpassword::prompt_password("Repose CI license key: ")?
    } else {
        io::read_to_string(io::stdin())?
    });
    let key = input.trim();
    check_key(key)?;
    let file = credentials()?;
    let parent = file
        .parent()
        .ok_or_else(|| io::Error::other("invalid credential path"))?;
    fs::create_dir_all(parent)?;
    let mut temp = tempfile::NamedTempFile::new_in(parent)?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        temp.as_file()
            .set_permissions(fs::Permissions::from_mode(0o600))?;
    }
    temp.write_all(key.as_bytes())?;
    temp.persist(&file).map_err(|e| e.error)?;
    println!("License key saved. The next test checks access.");
    Ok(())
}

fn test() -> io::Result<u8> {
    let cfg: Config = toml::from_str(&fs::read_to_string(".repose/ci.toml").map_err(|e| {
        io::Error::other(format!(
            "cannot read .repose/ci.toml ({e}). Run repose ci init first"
        ))
    })?)
    .map_err(io::Error::other)?;
    let token = Zeroizing::new(match env::var("REPOSE_CI_KEY") {
        Ok(value) => value,
        Err(env::VarError::NotPresent) if env::var_os("CI").is_none() => {
            fs::read_to_string(credentials()?)
                .map_err(|_| io::Error::other("run repose ci login or set REPOSE_CI_KEY"))?
        }
        _ => return Err(io::Error::other("CI requires the REPOSE_CI_KEY secret")),
    });
    let key = token.trim();
    check_key(key)?;
    let out = Path::new("artifacts/repose-ci");
    for path in [Path::new("artifacts"), out] {
        if path.is_symlink() {
            return Err(io::Error::other("refusing a linked artifacts directory"));
        }
    }
    if cfg.mode == "bundle" {
        if !cfg.args.is_empty() {
            return Err(io::Error::other("bundle mode takes no args"));
        }
        fs::create_dir_all(out)?;
        let verdict = out.join("verdict.json");
        if verdict.try_exists()? || verdict.is_symlink() {
            fs::remove_file(&verdict)?;
        }
        if !Path::new("deployment/manifest.json").is_file()
            || !Path::new("trust/root.pub.json").is_file()
        {
            return Err(io::Error::other(
                "missing deployment manifest or trust root",
            ));
        }
        let grant = match crate::license::authorize(key) {
            Ok(grant) => grant,
            Err(error) => {
                eprintln!("License: {error}");
                return Ok(4);
            }
        };
        let result =
            crate::bundle::run_bundle(&["verify".into(), "--now".into(), grant.iat.to_string()]);
        let data = serde_json::json!({"check":"bundle_integrity","approved":result.is_ok()});
        fs::File::create_new(verdict)?.write_all(data.to_string().as_bytes())?;
        if let Err(e) = result {
            eprintln!("Bundle rejected: {e}");
            return Ok(2);
        }
        println!("Signed bundle verified. No policy simulation requested.");
        return Ok(0);
    }
    let gate: std::ffi::OsString = match env::var_os("REPOSE_CI_GATE") {
        Some(path) => {
            if !Path::new(&path).is_absolute() {
                return Err(io::Error::other("REPOSE_CI_GATE must be an absolute path"));
            }
            path
        }
        None => {
            let sibling = env::current_exe()
                .ok()
                .and_then(|p| p.parent().map(|d| d.join("repose-ci")));
            if let Some(ref s) = sibling {
                if s.is_file() {
                    s.as_os_str().to_owned()
                } else {
                    std::ffi::OsString::from("repose-ci")
                }
            } else {
                std::ffi::OsString::from("repose-ci")
            }
        }
    };
    let mut cmd = Command::new(gate);
    cmd.env("REPOSE_CI_KEY", key);
    match cfg.mode.as_str() {
        "planner" => {
            cmd.arg("planner");
        }
        "policy" => {}
        _ => return Err(io::Error::other("mode must be bundle, policy or planner")),
    }
    cmd.arg("gate");
    if let Some(ref policy) = cfg.policy {
        cmd.arg("--candidate").arg(policy);
    }
    if let Some(episodes) = cfg.episodes {
        cmd.arg("--episodes").arg(episodes.to_string());
    }
    let status = cmd
        .args(cfg.args)
        .arg("--artifacts")
        .arg(out)
        .env_remove("REPOSE_API_KEY")
        .env_remove("REPOSE_CI_URL")
        .status()?;
    Ok(status.code().unwrap_or(1) as u8)
}

const HELP: &str = "Usage: repose ci <command>

  init   Create .repose/ci.toml and .github/workflows/repose-gate.yml
  login  Save a license key from a hidden prompt or stdin
  test   Request one run and check the signed bundle or configured project gate

Set REPOSE_CI_KEY in automation. Policy and planner modes require REPOSE_CI_GATE.
A license request sends a key, feature and random challenge. Results stay on the runner.";

pub fn run(args: &[String]) -> ExitCode {
    if args.is_empty() || args.iter().any(|a| matches!(a.as_str(), "-h" | "--help")) {
        println!("{HELP}");
        return ExitCode::SUCCESS;
    }
    let result = match args {
        [op] if op == "init" => init().map(|_| 0),
        [op] if op == "login" => login().map(|_| 0),
        [op] if op == "test" => test(),
        _ => Err(io::Error::other(HELP)),
    };
    match result {
        Ok(code) => ExitCode::from(code),
        Err(e) => {
            crate::ui::error("Repose CI", &e);
            ExitCode::FAILURE
        }
    }
}
