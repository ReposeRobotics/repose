use crate::{NewArgs, TEMPLATE_PATH, TEMPLATE_REPO, succeeds};
use std::fs;
use std::io::{self, Write};
use std::path::Path;
use std::process::Command;

pub(super) fn generate(args: &NewArgs) -> io::Result<()> {
    let scratch = tempfile::tempdir_in(".")?;
    let checkout = scratch.path().join("bridges");
    if !succeeds(Command::new("git").arg("--version")) {
        return custom_template(args, scratch.path(), None);
    }
    let status = Command::new("git")
        .args([
            "clone",
            "--quiet",
            "--depth=1",
            "--branch",
            &args.branch,
            "--",
            TEMPLATE_REPO,
        ])
        .arg(&checkout)
        .status()?;
    if !status.success() {
        return Err(io::Error::other(
            "could not download the bridges template; check the branch and network connection",
        ));
    }
    let source = checkout.join(TEMPLATE_PATH);
    // Only emulate the exact template rules we support. Let cargo-generate
    // interpret branches with other placeholders, ignore rules or hooks.
    let config: toml::Table =
        toml::from_str(include_str!("standard/cargo-generate.toml")).map_err(io::Error::other)?;
    let remote = fs::read_to_string(source.join("cargo-generate.toml"))
        .ok()
        .and_then(|text| toml::from_str::<toml::Table>(&text).ok());
    let hook = fs::read_to_string(source.join("select_robot.rhai"));
    if remote.as_ref() != Some(&config)
        || !hook.is_ok_and(|text| {
            text.replace("\r\n", "\n").trim()
                == include_str!("standard/select_robot.rhai")
                    .replace("\r\n", "\n")
                    .trim()
        })
    {
        return custom_template(args, scratch.path(), Some(&source));
    }
    let address = address(args, &config)?;
    let stage = scratch.path().join("project");
    prepare(&source, &stage, args, &address)?;
    // Let Cargo handle workspace membership, Git initialization and concurrent name conflicts.
    let status = Command::new("cargo")
        .args([
            "new",
            "--quiet",
            "--bin",
            "--vcs",
            if args.git { "git" } else { "none" },
            &args.name,
        ])
        .status()?;
    if !status.success() {
        return Err(io::Error::other("cargo new failed"));
    }
    let dest = Path::new(&args.name);
    fs::remove_file(dest.join("src/main.rs"))?;
    fs::remove_dir(dest.join("src"))?;
    for entry in fs::read_dir(stage)? {
        let entry = entry?;
        fs::rename(entry.path(), dest.join(entry.file_name()))?;
    }
    Ok(())
}

fn prepare(source: &Path, stage: &Path, args: &NewArgs, address: &str) -> io::Result<()> {
    let values = liquid::object!({
        "project-name": args.name.as_str(),
        "robot": args.robot.as_str(),
        "robot_address": address,
    });
    let parser = liquid::ParserBuilder::with_stdlib()
        .build()
        .map_err(io::Error::other)?;
    render(source, stage, &parser, &values, args)?;
    fs::rename(stage.join("Cargo.toml.liquid"), stage.join("Cargo.toml"))?;
    fs::rename(
        stage.join("robots").join(format!("{}.ron", args.robot)),
        stage.join("copperconfig.ron"),
    )?;
    fs::remove_dir_all(stage.join("robots"))?;
    Ok(())
}

fn render(
    source: &Path,
    dest: &Path,
    parser: &liquid::Parser,
    values: &liquid::Object,
    args: &NewArgs,
) -> io::Result<()> {
    fs::create_dir(dest)?;
    for entry in fs::read_dir(source)? {
        let entry = entry?;
        let name = entry.file_name();
        let file = name.to_string_lossy();
        if matches!(
            file.as_ref(),
            "cargo-generate.toml" | "select_robot.rhai" | "__pycache__"
        ) || (args.robot != "so_arm" && matches!(file.as_ref(), "sim" | "sim.rs" | ".cargo"))
        {
            continue;
        }
        let target = dest.join(&name);
        let kind = entry.file_type()?;
        if kind.is_dir() {
            render(&entry.path(), &target, parser, values, args)?;
        } else if kind.is_file() {
            let data = fs::read(entry.path())?;
            if let Ok(text) = std::str::from_utf8(&data)
                && (text.contains("{{") || text.contains("{%"))
            {
                let output = parser
                    .parse(text)
                    .and_then(|template| template.render(values))
                    .map_err(|error| {
                        io::Error::other(format!("{}: {error}", entry.path().display()))
                    })?;
                fs::write(target, output)?;
            } else {
                fs::copy(entry.path(), target)?;
            }
        } else {
            return Err(io::Error::other("unsupported file in template"));
        }
    }
    Ok(())
}

fn address(args: &NewArgs, config: &toml::Table) -> io::Result<String> {
    let condition = format!(r#"robot == "{}""#, args.robot);
    let mut field = config.get("conditional");
    for key in [condition.as_str(), "placeholders", "robot_address"] {
        field = field.and_then(|table| table.get(key));
    }
    let value = |key: &str| {
        field
            .and_then(|v| v.get(key))
            .and_then(toml::Value::as_str)
            .ok_or_else(|| io::Error::other(format!("missing robot_address {key}")))
    };
    let default = value("default")?;
    if args.robot == "so_arm" {
        return Ok(default.into());
    }
    print!("{} [{}]: ", value("prompt")?, default);
    io::stdout().flush()?;
    let mut input = String::new();
    if io::stdin().read_line(&mut input)? == 0 {
        return Err(io::Error::other("controller address prompt cancelled"));
    }
    let input = input.trim();
    Ok(if input.is_empty() { default } else { input }.into())
}

// Keep full template support for older branches and arbitrary Rhai hooks. Only
// fetch the general-purpose generator when the selected template requires it.
fn custom_template(args: &NewArgs, scratch: &Path, source: Option<&Path>) -> io::Result<()> {
    let mut cmd = Command::new("cargo");
    if !succeeds(Command::new("cargo").args(["generate", "--version"])) {
        eprintln!("This template needs the full generator. Building cargo-generate temporarily…");
        let status = Command::new("cargo")
            .args([
                "install",
                "cargo-generate",
                "--locked",
                "--version",
                "0.26.0",
                "--root",
            ])
            .arg(scratch)
            .status()?;
        if !status.success() {
            return Err(io::Error::other("could not build cargo-generate"));
        }
        cmd = Command::new(scratch.join("bin/cargo-generate"));
    }
    cmd.arg("generate");
    if !args.git {
        cmd.args(["--vcs", "none"]);
    }
    if let Some(path) = source {
        cmd.arg("--path").arg(path);
    } else {
        cmd.args([
            "--git",
            TEMPLATE_REPO,
            TEMPLATE_PATH,
            "--branch",
            &args.branch,
        ]);
    }
    cmd.args([
        "--bin",
        "--name",
        &args.name,
        "--force",
        "--define",
        &format!("robot={}", args.robot),
    ]);
    if args.robot == "so_arm" {
        cmd.arg("--silent");
    }
    if !cmd.status()?.success() {
        return Err(io::Error::other("template generation failed"));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn selects_one_profile_and_only_ships_the_simulator_for_so_arm() -> io::Result<()> {
        let scratch = tempfile::tempdir()?;
        let source = scratch.path().join("template");
        for dir in ["robots", "sim", ".cargo", "src"] {
            fs::create_dir_all(source.join(dir))?;
        }
        fs::write(source.join("Cargo.toml.liquid"), "{{project-name}}")?;
        fs::write(source.join("src/sim.rs"), "")?;
        for robot in crate::ROBOTS {
            fs::write(
                source.join(format!("robots/{robot}.ron")),
                format!("{robot} {{{{robot_address}}}}"),
            )?;
        }
        for robot in crate::ROBOTS {
            let dest = scratch.path().join(robot);
            let args = NewArgs {
                name: "my_robot".into(),
                robot: robot.into(),
                branch: "master".into(),
                starter: None,
                git: true,
                init_bundle: true,
                init_compliance: true,
            };
            prepare(&source, &dest, &args, "localhost:1234")?;
            assert_eq!(fs::read_to_string(dest.join("Cargo.toml"))?, "my_robot");
            assert_eq!(
                fs::read_to_string(dest.join("copperconfig.ron"))?,
                format!("{robot} localhost:1234")
            );
            assert!(!dest.join("robots").exists());
            for path in ["sim", "src/sim.rs", ".cargo"] {
                assert_eq!(dest.join(path).exists(), robot == "so_arm");
            }
        }
        Ok(())
    }
}
