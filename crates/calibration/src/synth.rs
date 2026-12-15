//! sim-made sessions: flies the routine in sim-core with a given profile
//! and writes a session exactly like the recorder would (commands as the
//! library's packets, telemetry as the drone's replies at the link's real
//! rate, timing and loss, truth.csv with the true pose). the fit's recovery
//! tests and the fidelity ci use these until real logs exist.
//!
//! owner: log format (M6 agent L).
