//! The failure taxonomy's causes and its one adapter: the routine's own failure text becomes a typed [`Failure`].
//!
//! This module is the only place in the library that reads failure text; everything after it matches on enums.

use jl_core::FailureStage as Stage;
use serde::Serialize;

/// Why an attempt failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize)]
pub enum Cause {
    /// The item was not seen where the routine looks.
    NotSeen,
    /// The item was seen only in part (something in front of it).
    PartlySeen,
    /// No collision-free plan.
    NoPath,
    /// No straight-line path.
    NoStraightLine,
    /// No inverse kinematics solution (no arm, no pose).
    NoIk,
    /// The plan started in collision.
    StartInCollision,
    /// The routine's capacity check refused the motion.
    Capacity,
    /// The motion was stopped (timeout, trip).
    Stopped,
    /// The fingers closed past the item.
    Missed,
    /// The item slipped out.
    Slipped,
    /// Centring on the item did not converge.
    OffAim,
    /// No grasp with the fingers clear of the fixture.
    FixtureBlocked,
    /// The place is taken (by what).
    Occupied(Occupancy),
    /// The placement check did not see the item placed.
    NotVerified,
    /// The item sits turned off the line it has to move along (a slide or push would drive it askew).
    Misaligned,
    /// The item hangs on its seat's lip instead of sitting in the seat.
    NotSeated,
    /// Something is stacked on the item.
    Stacked,
    /// The item lies on its side (a pose the routine does not pick from as it is).
    Toppled,
    /// Something stands in the sweep of a moving part (a door's swing): the routine's own clearing branch runs after
    /// a re-plan from the observed scene.
    SweepBlocked,
    /// A turned part (a door on its hinge) stopped short of its goal angle: the motion is to be finished.
    TurnedShort,
    /// A moving part (a drawer, a lid) is held shut by a latch or bolt: the routine's own unlatching branch runs on
    /// the attempt after a re-plan from the observed scene (floor 2026-11-24: 13 of 13), never after a plain retry.
    Latched,
    /// The arm that reaches the item cannot reach its place and the arm that reaches the place cannot reach the item:
    /// the routine's own pass between the arms (its relay branch) runs after a re-plan (floor 2026-11-24: 16 of 16).
    SplitReach,
    /// No room beside the item to set a tool down (something stands right in front of or behind it): the routine's
    /// own stroke from the free side runs after a re-plan (floor 2026-11-24: 8 of 8).
    NoRoomBeside,
    /// The tool the step needs is not on its rest: the routine fetches it and strokes after a re-plan (8 of 8).
    ToolAway,
    /// The item has to be turned end for end before it can be stood up from this side: the routine's own
    /// end-for-end turn runs after a regrasp (floor 2026-11-24: 8 of 8), never after a retry or a re-plan (0 of 12).
    EndForEnd,
    /// A keyed part went into its bore turned and stands proud on its key: it is to be picked off and set again.
    KeyTurned,

    /// The item shows the wrong side or stands the wrong way round for the step (its printed side, its keyed end):
    /// the routine's own turning move runs after a regrasp on the item it named (floor 2026-11-27: 7 of 10 next
    /// attempts done after a regrasp, 0 of 23 after a plain retry or a look).
    WrongSide,
    /// Something lies, stands or hangs where the motion goes (where the item would land, in the area to work, open
    /// over a handle): the routine's own clearing branch runs after a re-plan from the observed scene (floor
    /// 2026-11-27: 23 of 26 next attempts done after a re-plan, 0 of 24 after a plain retry).
    InTheWay,
    /// The item (or the part the step works on) is not where the step takes it from or leaves it: a fresh look over
    /// the routine's own pick region and a re-plan (floor 2026-11-27: 12 of 16 after a look, 1 of 15 after a retry).
    NotWhere,
    /// One hand has to hold something first (another door's pull, a spring catch kept drawn) while the other works
    /// the item: the routine's own two-hand branch runs on the attempt after a regrasp (floor 2026-11-30: 2 of 2 next
    /// attempts went on when a regrasp ran, a door and a drawer's catch; 0 of 30 after a re-plan or a plain retry).
    HoldFirst,

    /// The routine raised.
    RoutineError,
    /// A text no word family knows, naming the item (its first step is a regrasp on that item).
    UnknownItem,
    /// Nothing known.
    Unknown,
}

impl Cause {
    /// When its ladder is used up, the library gives no answer (the routine's own default applies) instead of an unsure
    /// give-up: the causes added from the 2026-11-21 floor logs answer sure or not at all.
    #[must_use]
    pub const fn silent_when_exhausted(self) -> bool {
        match self {
            Self::Misaligned
            | Self::NotSeated
            | Self::Stacked
            | Self::Toppled
            | Self::SweepBlocked
            | Self::TurnedShort
            | Self::Latched
            | Self::SplitReach
            | Self::NoRoomBeside
            | Self::ToolAway
            | Self::EndForEnd
            | Self::KeyTurned
            | Self::WrongSide
            | Self::InTheWay
            | Self::NotWhere
            | Self::HoldFirst => true,
            Self::NotSeen
            | Self::PartlySeen
            | Self::NoPath
            | Self::NoStraightLine
            | Self::NoIk
            | Self::StartInCollision
            | Self::Capacity
            | Self::Stopped
            | Self::Missed
            | Self::Slipped
            | Self::OffAim
            | Self::FixtureBlocked
            | Self::Occupied(_)
            | Self::NotVerified
            | Self::RoutineError
            | Self::UnknownItem
            | Self::Unknown => false,
        }
    }

    /// A short stable name.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::NotSeen => "not_seen",
            Self::PartlySeen => "partly_seen",
            Self::NoPath => "no_path",
            Self::NoStraightLine => "no_straight_line",
            Self::NoIk => "no_ik",
            Self::StartInCollision => "start_in_collision",
            Self::Capacity => "capacity",
            Self::Stopped => "stopped",
            Self::Missed => "missed",
            Self::Slipped => "slipped",
            Self::OffAim => "off_aim",
            Self::FixtureBlocked => "fixture_blocked",
            Self::Occupied(_) => "occupied",
            Self::NotVerified => "not_verified",
            Self::Misaligned => "misaligned",
            Self::NotSeated => "not_seated",
            Self::Stacked => "stacked",
            Self::Toppled => "toppled",
            Self::SweepBlocked => "sweep_blocked",
            Self::TurnedShort => "turned_short",
            Self::Latched => "latched",
            Self::SplitReach => "split_reach",
            Self::NoRoomBeside => "no_room_beside",
            Self::ToolAway => "tool_away",
            Self::EndForEnd => "end_for_end",
            Self::KeyTurned => "key_turned",
            Self::WrongSide => "wrong_side",
            Self::InTheWay => "in_the_way",
            Self::NotWhere => "not_where",
            Self::HoldFirst => "hold_first",
            Self::RoutineError => "routine_error",
            Self::UnknownItem => "unknown_item",
            Self::Unknown => "unknown",
        }
    }
}

/// What took the place, for [`Cause::Occupied`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize)]
pub enum Occupancy {
    /// Something left in the place (to the task's clear region).
    Leftover,
    /// Another step's part (to its own place).
    OtherPart,
    /// The first of several positions is taken.
    PositionTaken,
    /// Every position is taken.
    NoPosition,
    /// No free spot in the place fixture.
    NoSpot,
}

/// A classified failure.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Failure {
    /// The generic stage.
    pub stage: Stage,
    /// The cause.
    pub cause: Cause,
    /// The motion's label, when the text names one.
    pub label: Option<String>,
    /// The id of a routine branch that was skipped, when the text carries one.
    pub branch: Option<String>,
    /// The attempt ended before any motion.
    pub instant: bool,
}

/// A failure class: what ladders and the memory are indexed by (an occupied place's class includes what took it).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Class(pub Stage, pub Cause);

impl Class {
    /// `stage/cause`.
    #[must_use]
    pub fn key(self) -> String {
        format!("{}/{}", self.0.as_str(), self.1.as_str())
    }
}

impl Failure {
    /// Its class.
    #[must_use]
    pub const fn class(&self) -> Class {
        Class(self.stage, self.cause)
    }
}

const HEADS: [(&str, Cause); 4] = [
    ("no collision-free path (", Cause::NoPath),
    ("no straight-line path (", Cause::NoStraightLine),
    ("no collision-free ik (", Cause::NoIk),
    ("capacity check failed (", Cause::Capacity),
];

const PLAIN: &[(&str, Stage, Cause)] = &[
    // the item's own pose or seat, as the routine words it (before the generic phrases below)
    ("turned off the line", Stage::Place, Cause::Misaligned),
    ("hangs on the", Stage::Place, Cause::NotSeated),
    ("is not seated in the", Stage::Place, Cause::NotSeated),
    // a moving part's sweep and a turned part's angle (floor 2026-11-24: a hinged door)
    ("stands in the", Stage::Reach, Cause::SweepBlocked),
    ("not turned far enough", Stage::Verify, Cause::TurnedShort),
    // floor 2026-11-24: failures the routine answers with a branch of its own once the right step releases it
    ("bolted shut", Stage::Reach, Cause::Latched),
    ("latched shut", Stage::Reach, Cause::Latched),
    ("the hand that can pick it up cannot", Stage::Reach, Cause::SplitReach),
    ("no room to set the tool", Stage::Reach, Cause::NoRoomBeside),
    ("tool is not on its rest", Stage::PerceptionMiss, Cause::ToolAway),
    ("on top from this side", Stage::Grasp, Cause::EndForEnd),
    ("stands proud of the bore on its key", Stage::Place, Cause::KeyTurned),
    ("stacked on the item", Stage::Grasp, Cause::Stacked),
    ("is lying on its side", Stage::Grasp, Cause::Toppled),
    ("only partly seen", Stage::PerceptionMiss, Cause::PartlySeen),
    ("found at the pick", Stage::PerceptionMiss, Cause::NotSeen),
    ("not seen at the pick", Stage::PerceptionMiss, Cause::NotSeen),
    ("not found at the pick", Stage::PerceptionMiss, Cause::NotSeen),
    ("fixture walls", Stage::Grasp, Cause::FixtureBlocked),
    ("no arm reaches", Stage::Reach, Cause::NoIk),
    ("pre-grasp unreachable", Stage::Approach, Cause::NoIk),
    ("grasp missed", Stage::Grasp, Cause::Missed),
    ("off the aim", Stage::Grasp, Cause::OffAim),
    ("nothing between the fingers", Stage::Lift, Cause::Slipped),
    ("slipped out", Stage::Lift, Cause::Slipped),
    ("no free spot", Stage::Place, Cause::Occupied(Occupancy::NoSpot)),
    ("no free position", Stage::Place, Cause::Occupied(Occupancy::NoPosition)),
    (
        "first position is taken",
        Stage::Place,
        Cause::Occupied(Occupancy::PositionTaken),
    ),
    ("place is not empty", Stage::Place, Cause::Occupied(Occupancy::Leftover)),
    (
        "taken by another part",
        Stage::Place,
        Cause::Occupied(Occupancy::OtherPart),
    ),
    ("no collision-free release", Stage::Place, Cause::NoIk),
    ("placement not verified", Stage::Verify, Cause::NotVerified),
    ("cannot be slid aside", Stage::Reach, Cause::NoPath),
    ("push failed", Stage::Reach, Cause::NoPath),
    ("nowhere to set the front item down", Stage::Reach, Cause::NoPath),
    ("cannot be moved", Stage::Reach, Cause::NoPath),
    // word families, after every text the routine names on its own above (floor 2026-11-27, every procedure's
    // texts: each family has two or more texts behind it).
    // The item's pose or side: "the printed side of the standing box faces the wrong way to tip it over", "the cassette
    // stands the wrong way round for the keyed holder"
    ("the wrong way", Stage::Grasp, Cause::WrongSide),
    ("wrong side up", Stage::Grasp, Cause::WrongSide),
    ("upside down", Stage::Grasp, Cause::WrongSide),
    // floor 2026-11-30 (kitting, eight texts this morning's library filed as unknown: a re-plan first, 0 of 40 next
    // attempts; a regrasp 46 of 52): "the clip box lies with its printed side turned away from the front of the deck",
    // "the carton lies with its printed label face down on the deck", "the box stands upright on one of its ends
    // instead of lying flat", "the wiper lies crosswise in its tray", "the sponge sits crosswise in its tray", "the reel
    // box stands across the cradle's line, its barcode end a quarter turn from the reader"
    ("side turned away", Stage::Grasp, Cause::WrongSide),
    ("label turned away", Stage::Grasp, Cause::WrongSide),
    ("face down", Stage::Grasp, Cause::WrongSide),
    ("face up", Stage::Grasp, Cause::WrongSide),
    ("on one of its ends", Stage::Grasp, Cause::WrongSide),
    ("on its end instead", Stage::Grasp, Cause::WrongSide),
    ("crosswise", Stage::Grasp, Cause::WrongSide),
    ("stands across the", Stage::Grasp, Cause::WrongSide),
    ("lies across the", Stage::Grasp, Cause::WrongSide),
    ("a quarter turn from", Stage::Grasp, Cause::WrongSide),
    // one hand has to hold something first (floor 2026-11-30, two texts): "the hand has to hold the other door's pull
    // first: ... the narrow door must be gripped by its own pull and turned out before the wide one can move", "the
    // spring catch ... has to be kept drawn with one hand while the other hand pulls the drawer"
    ("has to hold the other", Stage::Reach, Cause::HoldFirst),
    ("must be held first", Stage::Reach, Cause::HoldFirst),
    ("kept drawn with one hand", Stage::Reach, Cause::HoldFirst),
    ("held back with one hand", Stage::Reach, Cause::HoldFirst),
    ("with one hand while the other", Stage::Reach, Cause::HoldFirst),
    // something in the way: "something lies where the box would land", "something is standing in the area to wipe",
    // "a small drawer above is left open over the bottom drawer's handle"
    ("lies where", Stage::Reach, Cause::InTheWay),
    ("would land", Stage::Reach, Cause::InTheWay),
    ("is standing in the", Stage::Reach, Cause::InTheWay),
    ("left open over", Stage::Reach, Cause::InTheWay),
    ("hangs over", Stage::Reach, Cause::InTheWay),
    ("in the way", Stage::Reach, Cause::InTheWay),
    // not seen, or not where the step takes it from: "the handle is not where the step leaves it", "the part for this
    // step of the job is not where the step takes it from", "handle not seen by the pole camera"
    ("not where the step", Stage::PerceptionMiss, Cause::NotWhere),
    ("is not where it", Stage::PerceptionMiss, Cause::NotWhere),
    ("not seen by the", Stage::PerceptionMiss, Cause::NotWhere),
    // reach or path: "no arm reaches both a grasp and a release", "cannot be stood up (no reachable grasp and turn)",
    // "pre-grasp unreachable": typed after the routine's own named motions, below
    // not seated: "it hangs on the dock's lip", "the part is not seated in the hole"
    ("not seated", Stage::Place, Cause::NotSeated),
    // reach or path (the family's general words, after every named pose and motion above)
    ("no reachable", Stage::Reach, Cause::NoIk),
    ("cannot reach", Stage::Reach, Cause::NoIk),
    ("unreachable", Stage::Reach, Cause::NoIk),
    ("trajectory timeout", Stage::Collision, Cause::Stopped),
    (" trip", Stage::Collision, Cause::Stopped),
    ("raised", Stage::Collision, Cause::RoutineError),
];

const LABEL_STAGE: [(&str, Stage); 15] = [
    ("look", Stage::PerceptionMiss),
    ("push", Stage::Reach),
    ("down beside", Stage::Reach),
    ("pre-grasp", Stage::Approach),
    ("hover", Stage::Approach),
    ("centre", Stage::Approach),
    ("release", Stage::Place),
    ("pre-place", Stage::Place),
    ("retreat", Stage::Place),
    ("back to pick", Stage::Place),
    ("set down", Stage::Place),
    ("transport", Stage::Transport),
    ("lift", Stage::Lift),
    ("descend", Stage::Approach),
    ("park", Stage::Collision),
];

const CAPTION_STAGE: [(&str, Stage); 8] = [
    ("look", Stage::PerceptionMiss),
    ("observe", Stage::PerceptionMiss),
    ("grasp", Stage::Grasp),
    ("lift", Stage::Lift),
    ("transport", Stage::Transport),
    ("release", Stage::Place),
    ("place", Stage::Place),
    ("clear", Stage::Reach),
];

fn caption_stage(caption: &str, default: Stage) -> Stage {
    let cap = caption.to_ascii_lowercase();
    CAPTION_STAGE
        .iter()
        .find(|(w, _)| cap.contains(w))
        .map_or(default, |&(_, s)| s)
}

fn label_stage(label: &str, caption: &str) -> Stage {
    let lab = label.to_ascii_lowercase();
    LABEL_STAGE
        .iter()
        .find(|(w, _)| lab.contains(w))
        .map_or_else(|| caption_stage(caption, Stage::Collision), |&(_, s)| s)
}

/// Words by which a routine's text names the item it works on.
const ITEM_WORDS: [&str; 4] = ["item", "part", "object", "piece"];

/// The (lowercased) text names the item: one of [`ITEM_WORDS`] as a whole word.
fn names_item(low: &str) -> bool {
    low.split(|c: char| !c.is_alphanumeric())
        .any(|w| ITEM_WORDS.contains(&w))
}

fn is_word(c: char) -> bool {
    c.is_alphanumeric() || c == '_'
}

/// `<word>:<id>: rest` (a skipped routine branch's id before the routine's text) -> (id, rest); else ("", text).
#[must_use]
pub fn strip_branch(text: &str) -> (&str, &str) {
    let Some((head, tail)) = text.split_once(':') else {
        return ("", text);
    };
    if head.is_empty() || !head.chars().all(is_word) {
        return ("", text);
    }
    let Some((id, rest)) = tail.split_once(": ") else {
        return ("", text);
    };
    if id.is_empty() || !id.chars().all(|c| is_word(c) || c == '.' || c == ':') {
        return ("", text);
    }
    (id, rest)
}

/// The first head found -> (label, the rest up to the closing parenthesis (lowercased), cause).
fn labelled<'a>(text: &'a str, low: &'a str) -> Option<(&'a str, &'a str, Cause)> {
    for &(head, cause) in &HEADS {
        let Some(i) = low.find(head) else { continue };
        let j = i.checked_add(head.len())?;
        let after = text.get(j..)?;
        let k = after.find([':', ')']).unwrap_or(after.len());
        if k == 0 {
            continue;
        }
        let label = after.get(..k)?.trim();
        let rest = low.get(j.checked_add(k)?..)?;
        let rest = rest.find(')').and_then(|e| rest.get(..e)).unwrap_or(rest);
        return Some((label, rest, cause));
    }
    None
}

/// The stage of a plain text's match: a stop or a raise is staged by the caption, every other cause by its text.
fn plain_stage(cause: Cause, stage: Stage, caption: &str) -> Stage {
    match cause {
        Cause::RoutineError | Cause::Stopped => caption_stage(caption, stage),
        Cause::NotSeen
        | Cause::PartlySeen
        | Cause::NoPath
        | Cause::NoStraightLine
        | Cause::NoIk
        | Cause::StartInCollision
        | Cause::Capacity
        | Cause::Missed
        | Cause::Slipped
        | Cause::OffAim
        | Cause::FixtureBlocked
        | Cause::Occupied(_)
        | Cause::NotVerified
        | Cause::Misaligned
        | Cause::NotSeated
        | Cause::Stacked
        | Cause::Toppled
        | Cause::SweepBlocked
        | Cause::TurnedShort
        | Cause::Latched
        | Cause::SplitReach
        | Cause::NoRoomBeside
        | Cause::ToolAway
        | Cause::EndForEnd
        | Cause::KeyTurned
        | Cause::WrongSide
        | Cause::InTheWay
        | Cause::NotWhere
        | Cause::HoldFirst
        | Cause::UnknownItem
        | Cause::Unknown => stage,
    }
}

/// The routine's failure text (and its caption when the text names no stage) -> a [`Failure`]. Total: every text gets
/// a stage and a cause.
#[must_use]
pub fn classify(reason: &str, caption: &str, instant: bool) -> Failure {
    let (branch, text) = strip_branch(reason.trim());
    let branch = (!branch.is_empty()).then(|| branch.to_owned());
    let low = text.to_ascii_lowercase();
    if let Some((label, rest, cause)) = labelled(text, &low) {
        let cause = match cause {
            Cause::NoPath if rest.starts_with(": start in collision") => Cause::StartInCollision,
            Cause::NoPath if rest.contains("ik failed") => Cause::NoIk,
            other @ (Cause::NotSeen
            | Cause::PartlySeen
            | Cause::NoPath
            | Cause::NoStraightLine
            | Cause::NoIk
            | Cause::StartInCollision
            | Cause::Capacity
            | Cause::Stopped
            | Cause::Missed
            | Cause::Slipped
            | Cause::OffAim
            | Cause::FixtureBlocked
            | Cause::Occupied(_)
            | Cause::NotVerified
            | Cause::Misaligned
            | Cause::NotSeated
            | Cause::Stacked
            | Cause::Toppled
            | Cause::SweepBlocked
            | Cause::TurnedShort
            | Cause::Latched
            | Cause::SplitReach
            | Cause::NoRoomBeside
            | Cause::ToolAway
            | Cause::EndForEnd
            | Cause::KeyTurned
            | Cause::WrongSide
            | Cause::InTheWay
            | Cause::NotWhere
            | Cause::HoldFirst
            | Cause::RoutineError
            | Cause::UnknownItem
            | Cause::Unknown) => other,
        };
        return Failure {
            stage: label_stage(label, caption),
            cause,
            label: Some(label.to_owned()),
            branch,
            instant,
        };
    }
    for &(sub, stage, cause) in PLAIN {
        if low.contains(sub) {
            return Failure {
                stage: plain_stage(cause, stage, caption),
                cause,
                label: None,
                branch,
                instant,
            };
        }
    }
    let cause = if names_item(&low) {
        Cause::UnknownItem
    } else {
        Cause::Unknown
    };
    let default = if instant {
        Stage::PerceptionMiss
    } else {
        Stage::Collision
    };
    Failure {
        stage: caption_stage(caption, default),
        cause,
        label: None,
        branch,
        instant,
    }
}

#[cfg(test)]
mod tests {
    use super::{Cause, classify};

    /// Each word family types today's floor texts (two or more per family, from every procedure that logged them) and
    /// a text worded for a procedure the bench has never run.
    #[test]
    fn word_families_type_the_floor_texts_and_new_wordings() {
        let cases: [(&str, Cause); 17] = [
            ("the printed side of the standing box faces the wrong way to tip it over from where it stands", Cause::WrongSide),
            ("the cassette stands the wrong way round for the keyed holder (its key end away from the notch)", Cause::WrongSide),
            ("the pallet label faces the wrong way for the scanner", Cause::WrongSide),
            ("something lies where the box would land", Cause::InTheWay),
            ("something is standing in the area to wipe", Cause::InTheWay),
            ("a small drawer above is left open over the bottom drawer's handle", Cause::InTheWay),
            ("a tote lies where the parcel would land on the belt", Cause::InTheWay),
            ("the handle is not where the step leaves it (pole camera)", Cause::NotWhere),
            ("step 3 (carton_into_drawer): the part for this step of the job is not where the step takes it from", Cause::NotWhere),
            ("handle not seen by the pole camera", Cause::NotWhere),
            ("the swab kit is not where the step takes it from", Cause::NotWhere),
            ("no arm reaches both a grasp and a release", Cause::NoIk),
            ("the item lying on its side cannot be stood up (no reachable grasp and turn)", Cause::NoIk),
            ("the spool on the top shelf is unreachable for both hands", Cause::NoIk),
            ("the item is not seated in the dock: it hangs on the dock's lip, its top 22 mm above its seat", Cause::NotSeated),
            ("the part is not seated in the hole", Cause::NotSeated),
            ("the fixture plate is not seated on its dowels", Cause::NotSeated),
        ];
        for (text, want) in cases {
            assert_eq!(classify(text, "", false).cause, want, "{text}");
        }
        // floor 2026-11-30 families, each with a text worded for a procedure the bench has never run
        let more: [(&str, Cause); 6] = [
            ("the clip box lies with its printed side turned away from the front of the deck", Cause::WrongSide),
            ("the sponge sits crosswise in its tray: held like that, its pad would twist", Cause::WrongSide),
            ("the parcel lies with its address label face down on the belt", Cause::WrongSide),
            ("the hand has to hold the other door's pull first: the narrow door covers the wide door's edge", Cause::HoldFirst),
            ("the spring catch on the cabinet's left is in: it has to be kept drawn with one hand while the other hand pulls the drawer", Cause::HoldFirst),
            ("the lid's clasp must be held back with one hand while the other lifts the lid", Cause::HoldFirst),
        ];
        for (text, want) in more {
            assert_eq!(classify(text, "", false).cause, want, "{text}");
        }
        assert_eq!(classify("the part's label is smudged", "", false).cause, Cause::UnknownItem);
        assert_eq!(classify("the drawer is not open far enough (pole camera)", "", false).cause, Cause::Unknown);
    }
}
