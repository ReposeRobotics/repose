//! `repose new <name>`: create a robot app from the repose-bridges template.
//!
//! The template (and the bridges it depends on) lives in
//! `ReposeRobotics/repose-bridges`; this command only checks prerequisites and
//! runs `cargo generate` with sensible defaults.

use std::env;
use std::io;
use std::path::Path;
use std::process::{Command, ExitCode};

const TEMPLATE_REPO: &str = "https://github.com/ReposeRobotics/repose-bridges.git";
const TEMPLATE_PATH: &str = "templates/robot-app";
const ROBOTS: [&str; 3] = ["so_arm", "ur5e", "igus_rebel"];
const USAGE: &str = "\
Usage: repose new <project_name> [--robot <robot>] [--branch <branch>]

Creates a robot app in a new directory from the repose-bridges template.

Options:
  --robot <robot>    so_arm (default, simulated SO-ARM100), ur5e, igus_rebel
  --branch <branch>  template branch to use (default: master)

With so_arm, `cd <project_name> && cargo run` starts the MuJoCo simulator for
you. ur5e and igus_rebel can move real hardware.";

struct NewArgs {
    name: String,
    robot: String,
    branch: String,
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
            println!("{USAGE}");
            return ExitCode::SUCCESS;
        }
        Some("new") => parse_new(&args[1..]).and_then(|args| create(&args)),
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
            flag if flag.starts_with('-') => {
                return Err(io::Error::other(format!(
                    "unknown option `{flag}`\n\n{USAGE}"
                )));
            }
            _ if name.is_some() => return Err(io::Error::other(USAGE)),
            _ => name = Some(arg.clone()),
        }
    }
    let name = name.ok_or_else(|| io::Error::other(USAGE))?;
    if !ROBOTS.contains(&robot.as_str()) {
        return Err(io::Error::other(format!(
            "unknown robot `{robot}`; choose one of {}",
            ROBOTS.join(", ")
        )));
    }
    // Lowercase only: cargo-generate would otherwise rename the directory
    // (`myRobot` -> `my-robot`) and the printed `cd` would be wrong.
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
    })
}

fn create(args: &NewArgs) -> io::Result<()> {
    if Path::new(&args.name).try_exists()? {
        return Err(io::Error::other(format!("{} already exists", args.name)));
    }
    if !succeeds(Command::new("cargo").args(["generate", "--version"])) {
        return Err(io::Error::other(
            "cargo-generate is missing; install it with `cargo install cargo-generate --locked`",
        ));
    }
    if args.robot == "so_arm"
        && !succeeds(Command::new("python3").args(["-c", "import venv, ensurepip"]))
    {
        return Err(io::Error::other(
            "the simulator needs Python 3 with venv and pip (e.g. `apt install python3-venv`)",
        ));
    }
    let mut generate = Command::new("cargo");
    generate.args([
        "generate",
        "--git",
        TEMPLATE_REPO,
        TEMPLATE_PATH,
        "--branch",
        &args.branch,
        "--name",
        &args.name,
        // Keep the directory exactly as validated above.
        "--force",
        "--define",
        &format!("robot={}", args.robot),
    ]);
    // The simulator has a fixed local address; hardware profiles still ask for theirs.
    if args.robot == "so_arm" {
        generate.arg("--silent");
    }
    if !generate.status()?.success() {
        return Err(io::Error::other(
            "template generation failed; check network access to github.com",
        ));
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
    Ok(())
}

fn succeeds(command: &mut Command) -> bool {
    command
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::null())
        .status()
        .is_ok_and(|status| status.success())
}
