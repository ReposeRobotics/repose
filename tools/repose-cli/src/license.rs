//! Meter admission only. This module has no access to the project or measurements.
use ed25519_dalek::{Signature, VerifyingKey};
use hex::decode as from_hex;
use serde::Deserialize;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

#[derive(Deserialize)]
struct Envelope {
    payload: String,
    signature: String,
}

#[derive(Deserialize)]
pub struct Grant {
    v: u8,
    nonce: String,
    feature: String,
    pub plan: String,
    pub iat: u64,
    exp: u64,
}

fn validate(
    reply: Envelope,
    key: &VerifyingKey,
    nonce: &str,
    feature: &str,
    now: u64,
) -> Result<Grant, String> {
    let sig = Signature::from_slice(&from_hex(&reply.signature).map_err(|e| e.to_string())?)
        .map_err(|e| e.to_string())?;
    key.verify_strict(reply.payload.as_bytes(), &sig)
        .map_err(|_| "invalid license signature")?;
    let grant: Grant = serde_json::from_str(&reply.payload).map_err(|e| e.to_string())?;
    if grant.v != 1
        || grant.nonce != nonce
        || grant.feature != feature
        || !matches!(grant.plan.as_str(), "free" | "pro" | "max")
        || grant.iat > now.saturating_add(30)
        || grant.exp <= now
        || grant.exp <= grant.iat
        || grant.exp - grant.iat > 90
    {
        return Err("expired or mismatched license authorization".into());
    }
    Ok(grant)
}

const PIN: &str = "cf17868acd890cccb0d7274beb2ca36869005e51c56beb60d8848e074ec958a7";

pub fn authorize(token: &str) -> Result<Grant, String> {
    let feature = "integrity";
    let public = VerifyingKey::from_bytes(
        &hex::decode(PIN)
            .map_err(|e| e.to_string())?
            .try_into()
            .map_err(|_| "invalid build pin")?,
    )
    .map_err(|_| "invalid build pin")?;
    let endpoint = "https://license.getrepose.dev/v1/authorize";
    let mut random = [0u8; 32];
    getrandom::fill(&mut random).map_err(|e| e.to_string())?;
    let nonce = hex::encode(random);
    let agent = ureq::AgentBuilder::new()
        .redirects(0)
        .timeout(Duration::from_secs(12))
        .build();
    let response = agent
        .post(endpoint)
        .set("Authorization", &format!("Bearer {token}"))
        .set("Content-Type", "application/json")
        .send_string(&serde_json::json!({"nonce":nonce,"feature":feature}).to_string())
        .map_err(|e| match e {
            ureq::Error::Status(429, _) => "monthly run quota exhausted".to_owned(),
            ureq::Error::Status(s, _) => format!("authorization denied (HTTP {s})"),
            _ => "license service unavailable; no automatic retry".to_owned(),
        })?;
    if response.status() != 200 {
        return Err("unexpected license response".into());
    }
    use std::io::Read;
    let reply: Envelope = serde_json::from_reader(response.into_reader().take(4096))
        .map_err(|_| "invalid license response")?;
    validate(
        reply,
        &public,
        &nonce,
        feature,
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_err(|e| e.to_string())?
            .as_secs(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use ed25519_dalek::{Signer, SigningKey};
    #[test]
    fn only_a_fresh_matching_signed_grant_is_accepted() {
        let sk = SigningKey::from_bytes(&[7; 32]);
        let key = sk.verifying_key();
        let reply = || {
            let payload =
                r#"{"v":1,"nonce":"abc","feature":"policy","plan":"pro","iat":100,"exp":190}"#
                    .to_owned();
            let signature = hex::encode(sk.sign(payload.as_bytes()).to_bytes());
            Envelope { payload, signature }
        };
        assert!(validate(reply(), &key, "abc", "policy", 101).is_ok());
        assert!(validate(reply(), &key, "xyz", "policy", 101).is_err());
        assert!(validate(reply(), &key, "abc", "planner", 101).is_err());
        assert!(validate(reply(), &key, "abc", "policy", 190).is_err());
        let mut bad = reply();
        bad.payload = bad.payload.replace("pro", "max");
        assert!(validate(bad, &key, "abc", "policy", 101).is_err());
    }
}
