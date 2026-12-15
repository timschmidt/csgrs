//! Parse the native HyperDRC command line and run the requested review.

use anyhow::Result;
use clap::Parser;

/// Let Clap handle help and invalid arguments. Delegate signal setup, check
/// execution and the active-findings exit policy to the CLI wrapper.
fn main() -> Result<()> {
    hyperdrc::run_cli(hyperdrc::Cli::parse())
}
