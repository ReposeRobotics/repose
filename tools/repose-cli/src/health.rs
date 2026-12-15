//! Read-only project checks shared by the home screen and diagnostics.
use crate::{bundle, cra, ui};
use repose_audit::Status;
use serde::Serialize;
use std::{
    io,
    path::Path,
    process::Command,
    time::{SystemTime, UNIX_EPOCH},
};

#[derive(Serialize, PartialEq)]
#[serde(rename_all = "snake_case")]
enum Level {
    Ok,
    Warning,
    Failed,
}
use Level::{Failed, Ok as Pass, Warning};

#[derive(Serialize)]
struct Check {
    label: &'static str,
    level: Level,
    detail: String,
}

fn check(label: &'static str, level: Level, detail: impl Into<String>) -> Check {
    Check {
        label,
        level,
        detail: detail.into(),
    }
}

fn tools(rows: &mut Vec<Check>) {
    for (tool, hint) in [
        ("rustc", "Install Rust 1.98+ for generated apps"),
        ("cargo", "Install Cargo with rustup"),
        ("git", "Install Git to download templates"),
    ] {
        let version = Command::new(tool)
            .arg("--version")
            .output()
            .ok()
            .filter(|o| o.status.success())
            .and_then(|o| String::from_utf8(o.stdout).ok())
            .and_then(|s| {
                s.split_whitespace()
                    .find(|v| v.starts_with(|c: char| c.is_ascii_digit()))
                    .map(str::to_owned)
            });
        let Some(version) = version else {
            rows.push(check(tool, Failed, hint));
            continue;
        };
        let mut parts = version.split('.').map(|s| s.parse::<u32>().ok());
        if tool == "rustc" && (parts.next().flatten(), parts.next().flatten()) < (Some(1), Some(98))
        {
            rows.push(check(
                tool,
                Failed,
                format!("{version} · generated apps need 1.98+ · rustup update stable"),
            ));
        } else {
            rows.push(check(tool, Pass, version));
        }
    }
    if crate::succeeds(Command::new("python3").args(["-I", "-c", "import venv, ensurepip"])) {
        rows.push(check("Simulator", Pass, "Python 3 · venv and ensurepip"));
    } else {
        rows.push(check(
            "Simulator",
            Warning,
            "SO-ARM100 needs Python 3 with venv and ensurepip",
        ));
    }
}

fn project(rows: &mut Vec<Check>) -> io::Result<()> {
    let dir = Path::new(".");
    let now = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_err(io::Error::other)?
        .as_secs();
    let evidence = repose_audit::collect_cra(dir, now)?;
    let mut present = 0;
    let mut total = 0;
    for f in evidence.report.findings {
        let level = match f.status {
            Status::Verified | Status::Present => Pass,
            Status::Failed => Failed,
            _ => Warning,
        };
        match f.id {
            "project" => rows.push(check("Project", level, f.detail)),
            "inventory" => {
                let detail = match f.status {
                    Status::Missing => "No Cargo.lock · cargo generate-lockfile".to_owned(),
                    Status::Present => f.detail.split(',').next().unwrap_or_default().to_owned(),
                    _ => f.detail,
                };
                rows.push(check("Dependencies", level, detail));
            }
            "assessment" => (),
            _ => {
                total += 1;
                present += usize::from(level == Pass);
                if level == Failed {
                    rows.push(check(f.id, Failed, f.detail));
                }
            }
        }
    }
    if dir.join(bundle::DEFAULT_BUNDLE_DIR).try_exists()? {
        match cra::verify(dir, &[Path::new(bundle::DEFAULT_ROOT_PUB)], now) {
            Ok((manifest, _, _, count)) => {
                use crate::crypto::VerificationPolicy;
                let (level, policy) = match manifest.verification_policy {
                    VerificationPolicy::HybridRequired => (Pass, "Ed25519 + ML-DSA-65"),
                    VerificationPolicy::Ed25519 => (Pass, "Ed25519"),
                    VerificationPolicy::HashOnly => (Warning, "Hash only"),
                };
                rows.push(check(
                    "Deployment",
                    level,
                    format!(
                        "{} · v{} · {policy}",
                        manifest.robot_name.escape_default(),
                        manifest.bundle_version
                    ),
                ));
                let noun = if count == 1 { "signer" } else { "signers" };
                rows.push(check(
                    "Trust store",
                    Pass,
                    if manifest.verification_policy == VerificationPolicy::HashOnly {
                        "Project-local root".to_owned()
                    } else {
                        format!("Project-local root · {count} {noun}")
                    },
                ));
                let config = cra::config_drift(dir, &manifest);
                rows.push(check(
                    "Configuration",
                    if config.status == Status::Verified {
                        Pass
                    } else {
                        Failed
                    },
                    if manifest.verification_policy == VerificationPolicy::HashOnly {
                        format!("{:?} · bundle digest comparison", config.status)
                    } else {
                        config.detail
                    },
                ));
            }
            Err(e) => rows.push(check(
                "Deployment",
                Failed,
                format!("{e} · check trusted roots with repose bundle verify --help"),
            )),
        }
    } else {
        if dir.join("copperconfig.ron").is_file() {
            rows.push(check(
                "Configuration",
                Warning,
                "copperconfig.ron · unsigned",
            ));
        }
        rows.push(check(
            "Deployment",
            Warning,
            "No bundle · repose bundle init --help",
        ));
    }
    rows.push(check(
        "CRA evidence",
        if present == total { Pass } else { Warning },
        format!("{present}/{total} present · repose audit"),
    ));
    Ok(())
}

pub fn run(command: &str, args: &[String]) -> io::Result<bool> {
    let doctor = command == "doctor";
    let json = match args {
        [] => false,
        [arg] if arg == "--json" => true,
        [arg] if arg == "--help" || arg == "-h" => {
            println!(
                "Usage: repose {command} [--json]\n\n{}\nRun in the project root. Exit 2 indicates failed checks.",
                if doctor {
                    "Check development tools and the current project."
                } else {
                    "Inspect project evidence and verify deployments against the project-local root."
                }
            );
            return Ok(false);
        }
        _ => {
            return Err(io::Error::other(format!(
                "Usage: repose {command} [--json]"
            )));
        }
    };
    let mut rows = Vec::new();
    if doctor {
        tools(&mut rows);
    }
    if Path::new("Cargo.toml").try_exists()? {
        project(&mut rows)?;
    } else {
        rows.push(check(
            "Project",
            if doctor { Warning } else { Failed },
            "No Cargo.toml · open a project root or run repose new",
        ));
    }
    let failures = rows.iter().filter(|r| r.level == Failed).count();
    let warnings = rows.iter().filter(|r| r.level == Warning).count();
    if json {
        println!(
            "{}",
            serde_json::json!({"checks":rows,"failed":failures,"warnings":warnings})
        );
    } else {
        println!(
            "  {}\n",
            ui::paint(
                if doctor { "Doctor" } else { "Project status" },
                ui::LAVENDER
            )
        );
        for row in &rows {
            let mark = match row.level {
                Pass => ui::paint("✓", ui::GREEN),
                Warning => ui::paint("!", ui::PEACH),
                Failed => ui::paint("✗", ui::RED),
            };
            let text: String = row.detail.chars().filter(|c| !c.is_control()).collect();
            if ui::narrow() {
                println!("  {mark}  {}\n     {text}", row.label);
            } else {
                println!("  {mark}  {:<15} {text}", row.label);
            }
        }
        println!(
            "\n  {} passed  ·  {warnings} warnings  ·  {failures} failed",
            rows.len() - warnings - failures
        );
    }
    Ok(failures > 0)
}
