//! `repose` CLI: create Repose robot apps and manage post-quantum signed deployment
//! bundles, root-signed trust stores, detached file signatures, and audit verification.

mod bundle;
mod ci;
mod cra;
mod crypto;
mod health;
mod license;
mod run;
mod starter;
mod template;
mod ui;

use std::env;
use std::io;
use std::path::Path;
use std::process::Command;
use std::process::ExitCode;

const TEMPLATE_REPO: &str = "https://github.com/ReposeRobotics/repose-bridges.git";
const TEMPLATE_PATH: &str = "templates/robot-app";
const ROBOTS: [&str; 3] = ["so_arm", "ur5e", "igus_rebel"];
const NEW_USAGE: &str = "\
Usage: repose new
       repose new <project_name> [--robot <robot>] [--example <name>] [--branch <branch>] [--no-bundle] [--no-compliance]

Creates a robot app in a new directory from the repose-bridges template and
initializes a post-quantum (Ed25519 + ML-DSA-65) trust store and signed
deployment/ bundle by default.

Run without arguments in a terminal for guided setup.

Options:
  --robot <robot>    so_arm (default, simulated SO-ARM100), ur5e, igus_rebel
  --example <name>  hello, blank, joint, cartesian, pick-place, planning, drawing
                    Motion examples are simulation-only. Hardware accepts blank.
  --branch <branch>  template branch to use (default: master)
  --no-bundle        skip initializing trust/ and signed deployment/ bundle
  --no-compliance    skip SECURITY.md, compliance/cra/ templates and the CI workflow

With so_arm, `cd <project_name> && cargo run` starts the MuJoCo simulator for
you. ur5e and igus_rebel can move real hardware.";

struct NewArgs {
    name: String,
    robot: String,
    branch: String,
    starter: Option<&'static starter::Starter>,
    git: bool,
    init_bundle: bool,
    init_compliance: bool,
}

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    let result = match args.first().map(String::as_str) {
        None => ui::home(),
        Some("-h" | "--help" | "help") => {
            ui::help();
            Ok(())
        }
        Some("status" | "doctor") => match health::run(&args[0], &args[1..]) {
            Ok(true) => return ExitCode::from(2),
            other => other.map(|_| ()),
        },
        Some("new") if args.len() == 1 && ui::interactive() => ui::wizard(),
        Some("new") if args[1..].iter().any(|a| a == "-h" || a == "--help") => {
            println!("{NEW_USAGE}");
            return ExitCode::SUCCESS;
        }
        Some("new") => parse_new(&args[1..]).and_then(|args| create(&args)),
        Some("run") => run::launch(&args[1..]),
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
        Some(other) => Err(ui::unknown(other)),
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            ui::error("repose", &error);
            ExitCode::FAILURE
        }
    }
}

fn parse_new(args: &[String]) -> io::Result<NewArgs> {
    let mut name = None;
    let mut example = None;
    let mut robot = String::from("so_arm");
    let mut branch = String::from("master");
    let mut init_bundle = true;
    let mut init_compliance = true;
    let mut iter = args.iter();
    while let Some(arg) = iter.next() {
        match arg.as_str() {
            "--robot" | "--branch" | "--example" => {
                let value = iter
                    .next()
                    .ok_or_else(|| io::Error::other(format!("{arg} needs a value")))?;
                if arg == "--example" {
                    example = Some(value);
                } else if arg == "--robot" {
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
        starter: example.map(|id| starter::select(id, &robot)).transpose()?,
        robot,
        branch,
        git: true,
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
    ui::progress("Preparing robot project");
    template::generate(args)?;
    if let Some(source) = args.starter.and_then(|s| s.source) {
        let path = Path::new(&args.name).join("src/program.rs");
        for part in [
            path.parent()
                .ok_or_else(|| io::Error::other("Missing src"))?,
            &path,
        ] {
            if part.symlink_metadata()?.is_symlink() {
                return Err(io::Error::other(
                    "Refusing to replace linked program source",
                ));
            }
        }
        let mut file = tempfile::NamedTempFile::new_in(&args.name)?;
        std::io::Write::write_all(&mut file, source.as_bytes())?;
        file.persist(path)?;
    }
    let bundle_summary = if args.init_bundle {
        ui::progress("Signing deployment");
        Some(bundle::init_project_bundle(
            Path::new(&args.name),
            &args.robot,
        )?)
    } else {
        None
    };
    if args.init_compliance {
        ui::progress("Writing CRA templates");
        cra::scaffold(Path::new(&args.name), true)?;
    }
    println!(
        "\n  {}  {}  ·  {}",
        ui::paint("Created", ui::GREEN),
        args.name,
        args.robot
    );
    if let Some(example) = args.starter {
        println!("  Program  ·  {}  ·  src/program.rs", example.id);
    }
    if let Some(summary) = bundle_summary {
        println!(
            "  Deployment v{}  ·  {} artifacts  ·  Ed25519 + ML-DSA-65",
            summary.bundle_version, summary.artifact_count
        );
        println!("  Keep .repose/keys/ private. Move root.key.json offline before production.");
    }
    if args.init_compliance {
        println!("  CRA templates  ·  SECURITY.md and compliance/cra/");
    }
    println!("\n    cd {}\n    repose doctor", args.name);
    if args.robot == "so_arm" {
        println!(
            "    repose run\n\n  First run installs MuJoCo in .venv. Edit src/program.rs to change motion."
        );
    } else {
        println!("\n  Hardware · cargo run can move the robot. Check copperconfig.ron first.");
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
