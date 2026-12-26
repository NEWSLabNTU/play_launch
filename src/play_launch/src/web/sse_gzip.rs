//! gzip for the SSE streams, flushed after every event (#272).
//!
//! `tower_http`'s `CompressionLayer` leaves `text/event-stream` alone on
//! purpose: it compresses into a buffer and sends when the buffer fills, so
//! an event could wait behind the next one indefinitely. This layer instead
//! ends each body frame (one event, or a keep-alive) with a sync flush, so
//! the browser can decode every event the moment it arrives, while the
//! stream keeps one compression window: a key or value repeated from an
//! earlier event costs a few bytes. Responses that are not SSE, or whose
//! client does not accept gzip, pass through untouched.

use axum::{
    body::{Body, Bytes},
    extract::Request,
    http::{HeaderValue, header},
    middleware::Next,
    response::Response,
};
use flate2::{Compression, write::GzEncoder};
use futures::StreamExt;
use std::io::Write;

/// A gzip stream that can be cut after any frame: [`Self::frame`] returns
/// the bytes that decode to everything written so far.
pub struct FrameGzip(GzEncoder<Vec<u8>>);

impl Default for FrameGzip {
    fn default() -> Self {
        Self(GzEncoder::new(Vec::new(), Compression::default()))
    }
}

impl FrameGzip {
    /// Compress one frame and sync-flush it.
    pub fn frame(&mut self, data: &[u8]) -> std::io::Result<Vec<u8>> {
        self.0.write_all(data)?;
        // flate2's `flush` is zlib's Z_SYNC_FLUSH: everything written so
        // far becomes decodable, and the stream goes on.
        self.0.flush()?;
        Ok(std::mem::take(self.0.get_mut()))
    }

    /// The gzip trailer, when the stream ends.
    pub fn finish(self) -> std::io::Result<Vec<u8>> {
        self.0.finish()
    }
}

fn accepts_gzip(req: &Request) -> bool {
    req.headers()
        .get_all(header::ACCEPT_ENCODING)
        .iter()
        .filter_map(|v| v.to_str().ok())
        .flat_map(|v| v.split(','))
        .any(|t| {
            let mut parts = t.split(';').map(str::trim);
            parts.next().is_some_and(|c| c.eq_ignore_ascii_case("gzip"))
                && !parts.any(|p| {
                    p.strip_prefix("q=")
                        .and_then(|q| q.trim().parse::<f32>().ok())
                        .is_some_and(|q| q <= 0.0)
                })
        })
}

/// The middleware: gzip an SSE response for a client that accepts it.
pub async fn gzip_sse(req: Request, next: Next) -> Response {
    let gzip = accepts_gzip(&req);
    let resp = next.run(req).await;
    let sse = resp
        .headers()
        .get(header::CONTENT_TYPE)
        .and_then(|v| v.to_str().ok())
        .is_some_and(|ct| ct.starts_with("text/event-stream"));
    if !gzip || !sse || resp.headers().contains_key(header::CONTENT_ENCODING) {
        return resp;
    }
    let (mut parts, body) = resp.into_parts();
    parts
        .headers
        .insert(header::CONTENT_ENCODING, HeaderValue::from_static("gzip"));
    parts.headers.remove(header::CONTENT_LENGTH);
    parts
        .headers
        .append(header::VARY, HeaderValue::from_static("accept-encoding"));
    let mut frames = body.into_data_stream();
    let out = async_stream::stream! {
        let mut gz = FrameGzip::default();
        while let Some(frame) = frames.next().await {
            let bytes = match frame {
                Ok(b) => b,
                Err(e) => {
                    yield Err(std::io::Error::other(e));
                    return;
                }
            };
            match gz.frame(&bytes) {
                Ok(z) if !z.is_empty() => yield Ok(Bytes::from(z)),
                Ok(_) => {}
                Err(e) => {
                    yield Err(e);
                    return;
                }
            }
        }
        match gz.finish() {
            Ok(z) if !z.is_empty() => yield Ok(Bytes::from(z)),
            Ok(_) => {}
            Err(e) => yield Err(e),
        }
    };
    Response::from_parts(parts, Body::from_stream(out))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// What a browser has decoded after the bytes received so far.
    fn decoded(z: &[u8]) -> String {
        let mut d = flate2::write::GzDecoder::new(Vec::new());
        d.write_all(z).unwrap();
        d.flush().unwrap();
        String::from_utf8(d.get_ref().clone()).unwrap()
    }

    /// Each event decodes as soon as its own frame arrives, before the next
    /// one is written, and a repeated event costs far less the second time.
    #[test]
    fn every_frame_decodes_on_arrival() {
        let mut gz = FrameGzip::default();
        let event = format!("data: {{\"open\":[{}]}}\n\n", "\"x\",".repeat(200));
        let mut wire = gz.frame(event.as_bytes()).unwrap();
        assert_eq!(decoded(&wire), event);
        let second = gz.frame(event.as_bytes()).unwrap();
        assert!(
            second.len() * 4 < event.len(),
            "{} of {}",
            second.len(),
            event.len()
        );
        wire.extend(second);
        assert_eq!(decoded(&wire), event.repeat(2));
        wire.extend(gz.finish().unwrap());
        assert_eq!(decoded(&wire), event.repeat(2));
    }

    #[test]
    fn only_a_client_that_accepts_gzip_gets_it() {
        let req = |v: &str| {
            Request::builder()
                .header(header::ACCEPT_ENCODING, v)
                .body(Body::empty())
                .unwrap()
        };
        assert!(accepts_gzip(&req("gzip, deflate, br")));
        assert!(accepts_gzip(&req("br;q=1.0, gzip;q=0.8")));
        assert!(!accepts_gzip(&req("gzip;q=0")));
        assert!(!accepts_gzip(&req("identity")));
        assert!(!accepts_gzip(&Request::new(Body::empty())));
    }
}
