use super::LOG_ENV;
use pimax_protocol::Error;
use pimax_protocol::log::LogStream;

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

const LOG_BURST: usize = 128;

pub(super) struct LogSession {
    logs: Vec<(&'static str, LogStream)>,
    mirror: bool,
    stop: Arc<AtomicBool>,
}

impl LogSession {
    pub(super) fn new(
        mcu_log: Option<LogStream>,
        panel_log: Option<LogStream>,
        stop: Arc<AtomicBool>,
    ) -> Option<Self> {
        let logs: Vec<_> = [("mcu", mcu_log), ("panel", panel_log)]
            .into_iter()
            .filter_map(|(name, log)| Some((name, log?)))
            .collect();
        (!logs.is_empty()).then(|| Self {
            logs,
            mirror: std::env::var(LOG_ENV).is_ok_and(|v| v != "0"),
            stop,
        })
    }

    pub(super) fn run(&mut self) -> Result<(), Error> {
        while !self.stop.load(Ordering::Relaxed) {
            for (tag, stream) in &mut self.logs {
                stream.drain(LOG_BURST, |line| {
                    if self.mirror {
                        eprintln!("[pimax/{tag}] {line}");
                    }
                })?;
            }
        }
        Ok(())
    }
}
