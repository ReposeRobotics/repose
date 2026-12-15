//! Programs for the robot-app template. The default comes from the template.
use std::io;

pub struct Starter {
    pub id: &'static str,
    pub label: &'static str,
    pub source: Option<&'static str>,
}

macro_rules! example {
    ($id:literal, $label:literal) => {
        Starter {
            id: $id,
            label: $label,
            source: Some(include_str!(concat!("../templates/programs/", $id, ".rs"))),
        }
    };
}

pub const STARTERS: &[Starter] = &[
    Starter {
        id: "hello",
        label: "Hello Robot       Move out and back",
        source: None,
    },
    example!("blank", "Blank             No motion steps"),
    example!("joint", "Joint motion      Sweep the base"),
    example!("cartesian", "Cartesian         Lift the tool and return"),
    example!(
        "pick-place",
        "Pick and place    Transfer path without grasping"
    ),
    example!(
        "planning",
        "Motion planning   Plan a collision-checked path"
    ),
    example!("drawing", "Drawing           Trace a square"),
];

pub fn select(id: &str, robot: &str) -> io::Result<&'static Starter> {
    let choice = STARTERS.iter().find(|s| s.id == id).ok_or_else(|| {
        io::Error::other(format!(
            "unknown example `{}` · choose {}",
            id.escape_default(),
            STARTERS.iter().map(|s| s.id).collect::<Vec<_>>().join(", ")
        ))
    })?;
    if robot != "so_arm" && choice.id != "blank" {
        return Err(io::Error::other(
            "Motion examples require the SO-ARM100 simulator. Use --example blank for hardware.",
        ));
    }
    Ok(choice)
}
