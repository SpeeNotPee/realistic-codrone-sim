//! a course's game pieces as the sim needs them (tracks, goals, switches,
//! blocks, bean bags, balls). owner G. groundwork: none

use crate::course::LoadedCourse;
use sim_core::PieceSetup;

pub fn piece_setup(_course: &LoadedCourse) -> PieceSetup {
    PieceSetup::default()
}
