//! LoRa link policy shared by both units.
//!
//! [`adr`] picks the rope's TX power each decision cycle from the winch's
//! downlink report and, when known, the winch<->rope distance.
//! [`cross_upload`] lets an upload request on one unit start one on the other.
#![cfg_attr(not(test), no_std)]

pub mod adr;
pub mod cross_upload;
