//! Human-facing terminal output. Keep machine output free of decoration.
use dialoguer::{Confirm, Input, MultiSelect, Select};
use std::{env, fmt};

pub const LAVENDER: u8 = 147;
pub const GREEN: u8 = 151;
pub const PEACH: u8 = 216;
pub const RED: u8 = 211;

struct WizardTheme;

impl dialoguer::theme::Theme for WizardTheme {
    fn format_select_prompt_item(
        &self,
        out: &mut dyn fmt::Write,
        text: &str,
        active: bool,
    ) -> fmt::Result {
        if active {
            write!(out, "  {} {}", paint("❯", LAVENDER), paint(text, LAVENDER))
        } else {
            write!(out, "    {text}")
        }
    }

    fn format_multi_select_prompt_item(
        &self,
        out: &mut dyn fmt::Write,
        text: &str,
        checked: bool,
        active: bool,
    ) -> fmt::Result {
        let marker = if checked {
            paint("✓", GREEN)
        } else {
            "○".into()
        };
        let cursor = if active {
            paint("❯", LAVENDER)
        } else {
            " ".into()
        };
        write!(out, "  {cursor} {marker} {text}")
    }
}

pub fn narrow() -> bool {
    io::stdout().is_terminal() && console::Term::stdout().size().1 < 64
}
use std::io::{self, IsTerminal};
use std::path::Path;

const COMMANDS: &[(&str, &str, &str)] = &[
    ("Project", "new", "Create a robot app with guided setup"),
    (
        "Project",
        "run",
        "Run a simulation or confirm a hardware launch",
    ),
    ("Project", "status", "Inspect configuration and deployment"),
    ("Project", "doctor", "Diagnose toolchain and project issues"),
    ("Project", "ci", "Configure and run licensed CI checks"),
    ("Security", "audit", "Collect CRA evidence offline"),
    ("Security", "bundle", "Sign or verify a deployment"),
    (
        "Security",
        "trust",
        "Manage trusted identities and revocations",
    ),
    ("Security", "keygen", "Create a hybrid signing keypair"),
    ("Security", "sign", "Sign a file"),
    (
        "Security",
        "verify",
        "Verify a file, bundle, trust store or audit log",
    ),
];

fn color() -> bool {
    env::var_os("NO_COLOR").is_none() && !matches!(env::var("TERM").as_deref(), Ok("dumb"))
}

pub fn interactive() -> bool {
    io::stdin().is_terminal()
        && io::stdout().is_terminal()
        && io::stderr().is_terminal()
        && env::var_os("CI").is_none()
        && !matches!(env::var("TERM").as_deref(), Ok("dumb"))
}

pub fn paint(text: &str, index: u8) -> String {
    if color() && io::stdout().is_terminal() {
        format!("\x1b[38;5;{index}m{text}\x1b[0m")
    } else {
        text.into()
    }
}

pub fn progress(text: &str) {
    if interactive() {
        eprintln!("  {}  {text}…", paint("◇", LAVENDER));
    }
}

pub fn error(context: &str, err: &io::Error) {
    let message = err.to_string();
    let marker = if color() && io::stderr().is_terminal() {
        "\x1b[38;5;211m✗\x1b[0m "
    } else {
        ""
    };
    eprintln!("{marker}{context}: {message}");
    if message.contains("signature verification failed") {
        eprintln!(
            "  Check the expected signer and trusted root. Review file changes before signing again."
        );
    } else if err.kind() == io::ErrorKind::NotFound {
        eprintln!(
            "  Check the path and working directory. Run `repose doctor` to check installed tools."
        );
    }
}

pub fn unknown(name: &str) -> io::Error {
    let suggestion = COMMANDS
        .iter()
        .map(|(_, cmd, _)| (strsim::osa_distance(name, cmd), cmd))
        .min()
        .filter(|(distance, _)| *distance <= 2)
        .map_or_else(
            || "Run `repose --help` to list commands.".to_owned(),
            |(_, cmd)| format!("Did you mean `repose {cmd}`?"),
        );
    io::Error::other(format!(
        "unknown command `{}`\n  {suggestion}",
        name.escape_default()
    ))
}

pub fn help() {
    println!("Usage: repose <command> [options]");
    let mut group = "";
    for &(section, command, summary) in COMMANDS {
        if group != section {
            group = section;
            println!("\n  {}", paint(group, LAVENDER));
        }
        if narrow() {
            println!("    {command}\n      {summary}");
        } else {
            println!("    {command:<9} {summary}");
        }
    }
    println!("\n  Try  repose new my_robot  ·  repose <command> --help");
}

pub fn home() -> io::Result<()> {
    let version = env!("CARGO_PKG_VERSION");
    if io::stdout().is_terminal() && console::Term::stdout().size().1 >= 44 {
        let logo = r"  █▀▀▄  █▀▀▀  █▀▀▄  █▀▀█  █▀▀▀  █▀▀▀
  █▄▄▀  █▀▀   █▄▄▀  █  █  ▀▀▀█  █▀▀
  █  █  █▄▄▄  █     █▄▄█  ▄▄▄█  █▄▄▄";
        println!(
            "\n{}\n  {}  v{version}\n",
            paint(logo, LAVENDER),
            paint("◆  Repose", GREEN)
        );
    } else {
        println!("◆  Repose  v{version}\n");
    }
    if Path::new("Cargo.toml").is_file() {
        crate::health::run("status", &[])?;
        if Path::new("sim/run.py").is_file() {
            println!("\n  repose run  ·  repose doctor  ·  repose --help");
        } else {
            println!("\n  repose doctor  ·  repose audit  ·  repose --help");
        }
    } else {
        help();
    }
    Ok(())
}

pub fn wizard() -> io::Result<()> {
    println!("\n  {}  Create a robot project\n", paint("◆", LAVENDER));
    let name = Input::<String>::new()
        .with_prompt("Project name")
        .validate_with(|value: &String| -> Result<(), String> {
            crate::parse_new(std::slice::from_ref(value)).map_err(|e| e.to_string())?;
            if Path::new(value).exists() {
                return Err("Directory already exists".into());
            }
            Ok(())
        })
        .interact_text()
        .map_err(io::Error::other)?;
    let Some(index) = Select::with_theme(&WizardTheme)
        .with_prompt("Robot  ·  ↑↓ select")
        .items([
            "SO-ARM100           Simulation",
            "Universal UR5e      Hardware",
            "igus ReBeL          Hardware",
        ])
        .default(0)
        .interact_opt()
        .map_err(io::Error::other)?
    else {
        return Ok(());
    };
    let starter = if index == 0 {
        let Some(choice) = Select::with_theme(&WizardTheme)
            .with_prompt("Starter program")
            .items(crate::starter::STARTERS.iter().map(|s| s.label))
            .default(0)
            .interact_opt()
            .map_err(io::Error::other)?
        else {
            return Ok(());
        };
        &crate::starter::STARTERS[choice]
    } else {
        println!("  Hardware projects start with a blank program.");
        crate::starter::select("blank", crate::ROBOTS[index])?
    };
    let Some(options) = MultiSelect::with_theme(&WizardTheme)
        .with_prompt("Setup  ·  Space toggles, Enter continues")
        .items([
            "Hybrid keys and signed deployment",
            "CRA templates and CI",
            "Initialize Git",
        ])
        .defaults(&[true; 3])
        .interact_opt()
        .map_err(io::Error::other)?
    else {
        return Ok(());
    };
    let mut args = crate::parse_new(&[name])?;
    args.robot = crate::ROBOTS[index].into();
    args.starter = Some(starter);
    args.init_bundle = options.contains(&0);
    args.init_compliance = options.contains(&1);
    args.git = options.contains(&2);
    if index != 0 {
        println!("  Hardware · running this app can move a physical robot.");
    }
    if Confirm::new()
        .with_prompt(format!("Create {} for {}?", args.name, args.robot))
        .default(index == 0)
        .interact_opt()
        .map_err(io::Error::other)?
        == Some(true)
    {
        crate::create(&args)?;
    } else {
        println!("  Cancelled");
    }
    Ok(())
}
