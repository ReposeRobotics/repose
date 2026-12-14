//! `repose` CLI: create Repose robot apps and manage post-quantum signed deployment
//! bundles, root-signed trust stores, detached file signatures, and audit verification.

mod bundle;
mod ci;
mod cra;
mod crypto;
mod license;
mod template;

use std::env;
use std::io;
use std::path::Path;
use std::process::Command;
use std::process::ExitCode;

const TEMPLATE_REPO: &str = "https://github.com/ReposeRobotics/repose-bridges.git";
const TEMPLATE_PATH: &str = "templates/robot-app";
const ROBOTS: [&str; 3] = ["so_arm", "ur5e", "igus_rebel"];
const USAGE: &str = "\
Usage: repose <command> [options]

Commands:
  ci      Configure and run licensed CI checks on your own runner
  audit   Collect EU Cyber Resilience Act readiness evidence (offline)
  new     Create a robot app from the repose-bridges template (with a signed PQ bundle by default)
  bundle  Initialize, sign, or verify a post-quantum deployment/ bundle
  trust   Initialize, rotate, revoke, or verify a root-signed trust store
  keygen  Generate an offline hybrid Ed25519 + ML-DSA-65 keypair
  sign    Create detached Ed25519 + ML-DSA-65 signatures for a file
  verify  Verify a deployment bundle, trust store, detached file signature, or audit archive

Run `repose <command> --help` for command options.";

const NEW_USAGE: &str = "\
Usage: repose new <project_name> [--robot <robot>] [--branch <branch>] [--no-bundle] [--no-compliance]

Creates a robot app in a new directory from the repose-bridges template and
initializes a post-quantum (Ed25519 + ML-DSA-65) trust store and signed
deployment/ bundle by default.

Options:
  --robot <robot>    so_arm (default, simulated SO-ARM100), ur5e, igus_rebel
  --branch <branch>  template branch to use (default: master)
  --no-bundle        skip initializing trust/ and signed deployment/ bundle
  --no-compliance    skip SECURITY.md, compliance/cra/ templates and the CI workflow

With so_arm, `cd <project_name> && cargo run` starts the MuJoCo simulator for
you. ur5e and igus_rebel can move real hardware.";

struct NewArgs {
    name: String,
    robot: String,
    branch: String,
    init_bundle: bool,
    init_compliance: bool,
}

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    let result = match args.first().map(String::as_str) {
        Some("-h" | "--help") | None => {
            println!("{USAGE}");
            return if args.is_empty() {
                ExitCode::FAILURE
            } else {
                ExitCode::SUCCESS
            };
        }
        Some("new") if args[1..].iter().any(|a| a == "-h" || a == "--help") => {
            println!("{NEW_USAGE}");
            return ExitCode::SUCCESS;
        }
        Some("new") => parse_new(&args[1..]).and_then(|args| create(&args)),
        Some("ci") => return ci::run(&args[1..]),
        Some("--version" | "-V") => {
            println!("repose {}", env!("CARGO_PKG_VERSION"));
            return ExitCode::SUCCESS;
        }
        Some("audit") => return cra::run(&args[1..]),
        Some("bundle") => bundle::run_bundle(&args[1..]),
        Some("trust") => bundle::run_trust(&args[1..]),
        Some("keygen") => bundle::run_keygen(&args[1..]),
        Some("sign") => bundle::run_sign(&args[1..]),
        Some("verify") => bundle::run_verify(&args[1..]),
        Some(other) => Err(io::Error::other(format!(
            "unknown command `{other}`\n\n{USAGE}"
        ))),
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("repose: {error}");
            ExitCode::FAILURE
        }
    }
}

fn parse_new(args: &[String]) -> io::Result<NewArgs> {
    let mut name = None;
    let mut robot = String::from("so_arm");
    let mut branch = String::from("master");
    let mut init_bundle = true;
    let mut init_compliance = true;
    let mut iter = args.iter();
    while let Some(arg) = iter.next() {
        match arg.as_str() {
            "--robot" | "--branch" => {
                let value = iter
                    .next()
                    .ok_or_else(|| io::Error::other(format!("{arg} needs a value")))?;
                if arg == "--robot" {
                    robot.clone_from(value);
                } else {
                    branch.clone_from(value);
                }
            }
            "--no-bundle" => init_bundle = false,
            "--no-compliance" => init_compliance = false,
            flag if flag.starts_with('-') => {
                return Err(io::Error::other(format!(
                    "unknown option `{flag}`\n\n{NEW_USAGE}"
                )));
            }
            _ if name.is_some() => return Err(io::Error::other(NEW_USAGE)),
            _ => name = Some(arg.clone()),
        }
    }
    let name = name.ok_or_else(|| io::Error::other(NEW_USAGE))?;
    if !ROBOTS.contains(&robot.as_str()) {
        return Err(io::Error::other(format!(
            "unknown robot `{robot}`; choose one of {}",
            ROBOTS.join(", ")
        )));
    }
    let valid_name = name.starts_with(|c: char| c.is_ascii_lowercase())
        && name
            .chars()
            .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || matches!(c, '_' | '-'))
        // The template already ships a `to_rrd` binary.
        && name != "to_rrd";
    if !valid_name {
        return Err(io::Error::other(
            "use a project name like my_robot (lowercase letters, digits, `_` or `-`)",
        ));
    }
    Ok(NewArgs {
        name,
        robot,
        branch,
        init_bundle,
        init_compliance,
    })
}

fn create(args: &NewArgs) -> io::Result<()> {
    if Path::new(&args.name).try_exists()? {
        return Err(io::Error::other(format!("{} already exists", args.name)));
    }
    if args.robot == "so_arm"
        && !succeeds(Command::new("python3").args(["-c", "import venv, ensurepip"]))
    {
        return Err(io::Error::other(
            "the simulator needs Python 3 with venv and pip (e.g. `apt install python3-venv`)",
        ));
    }
    template::generate(args)?;
    let bundle_summary = if args.init_bundle {
        Some(bundle::init_project_bundle(
            Path::new(&args.name),
            &args.robot,
        )?)
    } else {
        None
    };
    if args.init_compliance {
        cra::scaffold(Path::new(&args.name), true)?;
    }
    println!();
    if args.robot == "so_arm" {
        println!(
            "Created {0}. Run:\n\n    cd {0}\n    cargo run\n",
            args.name
        );
        println!("The first run builds the app and installs MuJoCo into .venv.");
        println!("Then edit src/program.rs to change the motion.");
    } else {
        println!(
            "Created {0}. `cd {0} && cargo run` moves the configured robot.",
            args.name
        );
        println!("Check the address in copperconfig.ron first.");
    }
    if let Some(summary) = bundle_summary {
        println!();
        println!(
            "Signed post-quantum deployment bundle initialized in {}/deployment/ (v{}, {} artifact(s), Ed25519 + ML-DSA-65).",
            args.name, summary.bundle_version, summary.artifact_count
        );
        println!("Verify:  cd {} && repose bundle verify", args.name);
        println!(
            "Re-sign: cd {} && repose bundle sign --from-project . --bump",
            args.name
        );
        println!(
            "Keys:    .repose/keys/ is gitignored; move root.key.json offline before production."
        );
    }
    if args.init_compliance {
        println!();
        println!(
            "CRA evidence templates written to {0}/SECURITY.md and {0}/compliance/cra/.",
            args.name
        );
        println!(
            "Check:   cd {} && repose audit   (see compliance/cra/README.md)",
            args.name
        );
    }
    Ok(())
}

fn succeeds(command: &mut Command) -> bool {
    command
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::null())
        .status()
        .is_ok_and(|status| status.success())
}
