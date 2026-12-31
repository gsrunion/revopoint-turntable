//! What the motion layer needs from a link, whether radio or simulated.

use async_trait::async_trait;

#[derive(Debug, thiserror::Error)]
pub enum LinkError {
    #[error("no turntable found: {0}")]
    NotFound(String),
    #[error("the Bluetooth link dropped")]
    Dropped,
    #[error("Bluetooth failed")]
    Bluetooth(#[from] btleplug::Error),
    #[error("{0}")]
    Other(String),
}

/// Moves text in both directions and knows nothing about motion.
#[async_trait]
pub trait Transport: Send {
    /// Bring the link up, ready to receive before it returns. May be called
    /// again after `disconnect`.
    async fn connect(&mut self) -> Result<(), LinkError>;
    /// Send one complete frame.
    async fn write(&mut self, frame: &str) -> Result<(), LinkError>;
    /// Wait for the next chunk of text. Must be safe to cancel.
    async fn read(&mut self) -> Result<String, LinkError>;
    /// Take the link down. Never fails: there is nothing useful to do about it.
    async fn disconnect(&mut self);
}
