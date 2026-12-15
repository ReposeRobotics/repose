//! Launch the robot-app template in the current directory. Cargo runs project code.
use crate::{bundle, cra, crypto, ui};
use serde::Deserialize;
use std::{
    collections::BTreeMap,
    io::{self, Read, Write},
    path::Path,
    process::{Command, Stdio},
    time::{SystemTime, UNIX_EPOCH},
};

const HELP: &str = "Usage: repose run [--headless | --hardware] [--release]

  Default      SO-ARM100 simulation with the MuJoCo viewer
  --headless   Simulate without a window
  --release    Build the optimized Cargo profile
  --hardware   Require a signed hardware profile and interactive confirmation

Run only in trusted project roots. Cargo executes project code. Bundle checks
cover deployment artifacts and configuration, not the Rust program.";

#[derive(Deserialize)]
struct Graph {
    bridges: Vec<Bridge>,
}
#[derive(Deserialize)]
struct Bridge {
    #[serde(rename = "type")]
    kind: String,
    config: BTreeMap<String, ron::Value>,
}

fn read(path: &str) -> io::Result<String> {
    String::from_utf8(
        crypto::read_bounded_regular_file_no_symlink(Path::new(path), 4 * 1024 * 1024).map_err(
            |e| io::Error::other(format!("{path}: {e}. Run from a generated robot project.")),
        )?,
    )
    .map_err(|_| io::Error::other(format!("Invalid UTF-8 in {path}")))
}

fn profile(manifest: &toml::Value, graph: &Graph) -> io::Result<(&'static str, String)> {
    let [bridge] = graph.bridges.as_slice() else {
        return Err(io::Error::other("Expected exactly one robot bridge"));
    };
    let (robot, dependency) = match bridge.kind.as_str() {
        "sim::SimRobot<5>" => ("so_arm", "repose-mujoco-sim"),
        "repose_ur::CuUrBridge" => ("ur5e", "repose-ur"),
        "repose_igus_cri::CuIgusCriBridge" => ("igus_rebel", "repose-igus-cri"),
        _ => {
            return Err(io::Error::other(
                "Unrecognized robot bridge. Check copperconfig.ron.",
            ));
        }
    };
    let deps = manifest
        .get("dependencies")
        .and_then(toml::Value::as_table)
        .ok_or_else(|| io::Error::other("Missing Cargo dependencies"))?;
    if !deps.contains_key(dependency)
        || ["repose-mujoco-sim", "repose-ur", "repose-igus-cri"]
            .iter()
            .any(|&key| key != dependency && deps.contains_key(key))
    {
        return Err(io::Error::other(
            "Cargo dependencies and robot bridge disagree",
        ));
    }
    let endpoint = if robot == "so_arm" {
        if bridge.config.get("host") != Some(&ron::Value::String("127.0.0.1".into()))
            || bridge
                .config
                .get("port")
                .cloned()
                .and_then(|v| v.into_rust::<u16>().ok())
                != Some(55091)
        {
            return Err(io::Error::other(
                "Expected the local MuJoCo endpoint 127.0.0.1:55091",
            ));
        }
        "127.0.0.1:55091".to_owned()
    } else {
        match bridge.config.get("address") {
            Some(ron::Value::String(address)) if !address.trim().is_empty() => {
                address.escape_default().to_string()
            }
            _ => return Err(io::Error::other("Missing hardware address")),
        }
    };
    Ok((robot, endpoint))
}

fn verify(robot: &str) -> io::Result<()> {
    let dir = Path::new(".");
    if !dir.join(bundle::DEFAULT_BUNDLE_DIR).try_exists()? {
        if robot != "so_arm" || dir.join("trust").try_exists()? {
            return Err(io::Error::other(
                "Missing deployment. Restore the signed bundle before running.",
            ));
        }
        println!("  !  Unsigned simulation");
        return Ok(());
    }
    let now = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_err(io::Error::other)?
        .as_secs();
    let (manifest, _, _, _) = cra::verify(dir, &[Path::new(bundle::DEFAULT_ROOT_PUB)], now)
        .map_err(|e| io::Error::other(format!("Deployment verification failed: {e}")))?;
    if manifest.robot_name != robot
        || manifest.verification_policy == crypto::VerificationPolicy::HashOnly
    {
        return Err(io::Error::other(
            "Expected a signed deployment for the selected robot",
        ));
    }
    let config = cra::config_drift(dir, &manifest);
    if config.status != repose_audit::Status::Verified {
        return Err(io::Error::other(config.detail));
    }
    println!(
        "  {}  Deployment v{} · project-local root · configuration matches",
        ui::paint("✓", ui::GREEN),
        manifest.bundle_version
    );
    Ok(())
}

pub fn launch(args: &[String]) -> io::Result<()> {
    let (mut hardware, mut headless, mut release) = (false, false, false);
    for arg in args {
        match arg.as_str() {
            "--headless" => headless = true,
            "--hardware" => hardware = true,
            "--release" => release = true,
            "--help" | "-h" => {
                println!("{HELP}");
                return Ok(());
            }
            _ => return Err(io::Error::other(HELP)),
        }
    }
    if hardware && headless {
        return Err(io::Error::other("--headless is simulation-only"));
    }
    let manifest: toml::Value = toml::from_str(&read("Cargo.toml")?).map_err(io::Error::other)?;
    let graph: Graph = ron::from_str(&read("copperconfig.ron")?).map_err(io::Error::other)?;
    let (robot, endpoint) = profile(&manifest, &graph)?;
    if hardware != (robot != "so_arm") {
        return Err(io::Error::other(if hardware {
            "This is a simulator project. Remove --hardware."
        } else {
            "Physical robot detected. Review the program and use repose run --hardware in a terminal."
        }));
    }
    let name = manifest
        .get("package")
        .and_then(|p| p.get("name"))
        .and_then(toml::Value::as_str)
        .filter(|s| {
            !s.is_empty()
                && s.chars()
                    .all(|c| c.is_ascii_alphanumeric() || matches!(c, '-' | '_'))
        })
        .ok_or_else(|| io::Error::other("Invalid Cargo package name"))?;
    if !hardware {
        if !cfg!(unix) {
            return Err(io::Error::other(
                "The MuJoCo runner requires macOS or Linux",
            ));
        }
        let config: toml::Value =
            toml::from_str(&read(".cargo/config.toml")?).map_err(io::Error::other)?;
        let runner = config
            .get("target")
            .and_then(|v| v.get("cfg(unix)"))
            .and_then(|v| v.get("runner"))
            .and_then(toml::Value::as_array);
        if !runner.is_some_and(|r| {
            r.iter()
                .map(toml::Value::as_str)
                .eq([Some("python3"), Some("sim/run.py"), Some(name)])
        }) || !Path::new("sim/run.py").is_file()
            || !Path::new("sim/sidecar.py").is_file()
        {
            return Err(io::Error::other(
                "Restore the generated MuJoCo runner and .cargo/config.toml",
            ));
        }
    }
    println!(
        "\n  {}  {name}  ·  {robot}  ·  {endpoint}",
        ui::paint("◆", ui::LAVENDER)
    );
    verify(robot)?;
    if hardware {
        if !ui::interactive() {
            return Err(io::Error::other(
                "Hardware launch requires an interactive terminal",
            ));
        }
        if !dialoguer::Confirm::new()
            .with_prompt(format!(
                "This program can move {robot} at {endpoint}. Start hardware?"
            ))
            .default(false)
            .interact()
            .map_err(io::Error::other)?
        {
            println!("  Cancelled");
            return Ok(());
        }
    }
    let mut cargo = Command::new("cargo");
    cargo.args(["run", "--bin", name]);
    if release {
        cargo.arg("--release");
    }
    if Path::new("Cargo.lock").is_file() {
        cargo.arg("--locked");
    }
    if !hardware && !headless {
        cargo.args(["--", "--viewer"]);
    }
    ui::progress("Building src/program.rs");
    execute(&mut cargo)
}

fn execute(command: &mut Command) -> io::Result<()> {
    let mut child = command.stdout(Stdio::piped()).spawn()?;
    let out = child
        .stdout
        .take()
        .ok_or_else(|| io::Error::other("Missing Cargo output"))?;
    let result = forward(out, io::stdout().lock());
    let status = child.wait()?;
    let failed = result?;
    if !status.success() {
        return Err(io::Error::other(format!(
            "Cargo run failed ({status}). See output above."
        )));
    }
    if failed {
        return Err(io::Error::other(
            "Program reported a failure. Review the steps in src/program.rs.",
        ));
    }
    Ok(())
}

// The viewer prints a prompt without a newline before waiting for Enter.
// Forward raw bytes immediately and inspect only bounded runner status lines.
fn forward(mut input: impl Read, mut output: impl Write) -> io::Result<bool> {
    let mut buf = [0; 8192];
    let mut line = Vec::new();
    let mut failed = false;
    loop {
        let n = input.read(&mut buf)?;
        if n == 0 {
            break;
        }
        output.write_all(&buf[..n])?;
        output.flush()?;
        for chunk in buf[..n].split_inclusive(|&byte| byte == b'\n') {
            line.extend_from_slice(&chunk[..chunk.len().min(1024 - line.len())]);
            if chunk.ends_with(b"\n") {
                if let Some(event) = String::from_utf8_lossy(&line).strip_prefix("program: ") {
                    failed |= ["failed", "timed out", "rejected"]
                        .iter()
                        .any(|s| event.contains(s));
                }
                line.clear();
            }
        }
    }
    Ok(failed)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn forwards_partial_prompts_and_catches_failures_across_reads() {
        let mut bytes = vec![b'x'; 8187];
        bytes.extend_from_slice(b"\nprogram: pre-flight failed, nothing moved\nPress Enter");
        let mut seen = Vec::new();
        assert!(forward(bytes.as_slice(), &mut seen).unwrap());
        assert_eq!(seen, bytes);
    }
}
