//! The four requests this needs of an S3-compatible host, signed as in
//! "Signature Version 4". Keys come from the environment and go nowhere else.
use super::{hash, hex, refused, retry, Result};
use sha2::{Digest, Sha256};
use std::time::SystemTime;

pub struct Bucket {
    agent: ureq::Agent,
    /// Scheme and host.
    endpoint: String,
    region: String,
    bucket: String,
    /// Empty or with a slash at its end.
    prefix: String,
    key: String,
    secret: String,
    token: Option<String>,
}

type Answer = std::result::Result<(u16, Vec<u8>), (bool, String)>;

fn hmac(key: &[u8], text: &str) -> [u8; 32] {
    let mut block = [0; 64];
    // Longer keys would have to be hashed. The secret has "AWS4" and 40 letters.
    if key.len() > 64 { block[..32].copy_from_slice(&hash(key)) } else { block[..key.len()].copy_from_slice(key) }
    let inner = Sha256::new().chain_update(block.map(|b| b ^ 0x36)).chain_update(text).finalize();
    Sha256::new().chain_update(block.map(|b| b ^ 0x5c)).chain_update(inner).finalize().into()
}

fn encode(text: &str, slash: bool) -> String {
    text.bytes().map(|b| match b {
        b'A'..=b'Z' | b'a'..=b'z' | b'0'..=b'9' | b'-' | b'.' | b'_' | b'~' => char::from(b).to_string(),
        b'/' if slash => "/".into(),
        _ => format!("%{b:02X}"),
    }).collect()
}

/// `YYYYMMDD` `T` `HHMMSS` `Z`, from seconds since 1970.
fn stamp(seconds: u64) -> String {
    let (days, s) = ((seconds / 86_400) as i64, seconds % 86_400);
    // Years that begin in March, after Howard Hinnant's `civil_from_days`.
    let z = days + 719_468;
    let (era, doe) = (z.div_euclid(146_097), z.rem_euclid(146_097));
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let (day, month) = (doy - (153 * mp + 2) / 5 + 1, if mp < 10 { mp + 3 } else { mp - 9 });
    let year = yoe + era * 400 + i64::from(month <= 2);
    format!("{year:04}{month:02}{day:02}T{:02}{:02}{:02}Z", s / 3600, s / 60 % 60, s % 60)
}

fn between<'a>(text: &'a str, tag: &str) -> Option<&'a str> {
    Some(text.split_once(&format!("<{tag}>"))?.1.split_once(&format!("</{tag}>"))?.0)
}

impl Bucket {
    pub fn from_env(target: &str, agent: ureq::Agent) -> Result<Self> {
        let get = |name: &str| std::env::var(name).ok().filter(|v| !v.is_empty());
        let need = |name: &str| get(name).ok_or_else(|| format!("{name} isn't set"));
        let region = get("AWS_REGION").unwrap_or_else(|| "auto".into());
        Self::new(target, agent, &need("AWS_ENDPOINT_URL")?, region, [need("AWS_ACCESS_KEY_ID")?, need("AWS_SECRET_ACCESS_KEY")?], get("AWS_SESSION_TOKEN"))
    }

    pub fn new(target: &str, agent: ureq::Agent, endpoint: &str, region: String, [key, secret]: [String; 2], token: Option<String>) -> Result<Self> {
        let endpoint = endpoint.trim_end_matches('/').to_owned();
        let host = endpoint.split_once("://").map(|e| e.1).filter(|h| !h.is_empty() && !h.contains('/')).ok_or("AWS_ENDPOINT_URL needs https:// and a host, no path")?;
        // The signature hides the secret, but not what is sent.
        if !endpoint.starts_with("https://") && !matches!(host.split(':').next(), Some("localhost" | "127.0.0.1")) { return Err("AWS_ENDPOINT_URL must be https://".into()); }
        let (bucket, prefix) = target.trim_matches('/').split_once('/').unwrap_or((target.trim_matches('/'), ""));
        if bucket.is_empty() { return Err("which bucket?".into()); }
        let prefix = if prefix.is_empty() { String::new() } else { format!("{prefix}/") };
        Ok(Self { agent, bucket: bucket.into(), prefix, region, key, secret, token, endpoint })
    }

    /// The headers that vouch for a request. `path` and `query` are encoded.
    fn sign(&self, method: &str, path: &str, query: &str, payload: &str, now: &str) -> Vec<(&'static str, String)> {
        let host = self.endpoint.split_once("://").map_or("", |e| e.1);
        let mut signed = vec![("host", host.to_owned()), ("x-amz-content-sha256", payload.to_owned()), ("x-amz-date", now.to_owned())];
        signed.extend(self.token.clone().map(|t| ("x-amz-security-token", t)));
        let names = signed.iter().map(|h| h.0).collect::<Vec<_>>().join(";");
        let lines: String = signed.iter().map(|(name, value)| format!("{name}:{value}\n")).collect();
        let request = format!("{method}\n{path}\n{query}\n{lines}\n{names}\n{payload}");
        let scope = format!("{}/{}/s3/aws4_request", &now[..8], self.region);
        let text = format!("AWS4-HMAC-SHA256\n{now}\n{scope}\n{}", hex(&hash(request.as_bytes())));
        let key = [&now[..8], &self.region, "s3", "aws4_request"].iter().fold(format!("AWS4{}", self.secret).into_bytes(), |key, part| hmac(&key, part).to_vec());
        let authorization = format!("AWS4-HMAC-SHA256 Credential={}/{scope},SignedHeaders={names},Signature={}", self.key, hex(&hmac(&key, &text)));
        // The client adds the host itself.
        signed.drain(1..).chain([("authorization", authorization)]).collect()
    }

    fn ask(&self, method: &str, path: &str, query: &str, body: Option<(&[u8], &str)>) -> Answer {
        let path = format!("/{}{}", encode(&self.bucket, false), if path.is_empty() { String::new() } else { format!("/{}", encode(path, true)) });
        let now = stamp(SystemTime::UNIX_EPOCH.elapsed().unwrap_or_default().as_secs());
        let headers = self.sign(method, &path, query, &hex(&hash(body.map_or(&[], |b| b.0))), &now);
        let url = format!("{}{path}{}{query}", self.endpoint, if query.is_empty() { "" } else { "?" });
        let sent = match body {
            Some((bytes, cache)) => headers.iter().fold(self.agent.put(url), |r, (name, value)| r.header(*name, value))
                .header("content-type", "application/octet-stream").header("cache-control", cache).send(bytes),
            None => headers.iter().fold(self.agent.get(url), |r, (name, value)| r.header(*name, value)).call(),
        };
        let mut response = sent.map_err(|e| (true, e.to_string()))?;
        let status = response.status().as_u16();
        response.body_mut().with_config().limit(32 << 20).read_to_vec().map(|b| (status, b)).map_err(|e| (true, e.to_string()))
    }

    pub fn put(&self, path: &str, bytes: &[u8], cache: &str) -> Result<()> {
        retry(path, || match self.ask("PUT", &format!("{}{path}", self.prefix), "", Some((bytes, cache)))? {
            (200..=299, _) => Ok(()),
            (status, body) => Err(refused(status, &String::from_utf8_lossy(&body))),
        })
    }

    /// None if there is no such thing.
    pub fn get(&self, path: &str) -> Result<Option<Vec<u8>>> {
        retry(path, || match self.ask("GET", &format!("{}{path}", self.prefix), "", None)? {
            (200, body) => Ok(Some(body)),
            (404, _) => Ok(None),
            (status, body) => Err(refused(status, &String::from_utf8_lossy(&body))),
        })
    }

    /// Paths that begin so, with their sizes.
    pub fn list(&self, begin: &str) -> Result<Vec<(String, u64)>> {
        let (mut all, mut next) = (vec![], None::<String>);
        loop {
            // Sorted by name, as the signature wants it.
            let more = next.map(|t| format!("continuation-token={}&", encode(&t, false))).unwrap_or_default();
            let query = format!("{more}list-type=2&prefix={}", encode(&format!("{}{begin}", self.prefix), false));
            let page = retry("listing the bucket", || match self.ask("GET", "", &query, None)? {
                (200, body) => Ok(String::from_utf8_lossy(&body).into_owned()),
                (status, body) => Err(refused(status, &String::from_utf8_lossy(&body))),
            })?;
            for item in page.split("<Contents>").skip(1) {
                // Our own names have nothing that XML would escape.
                let (Some(key), Some(size)) = (between(item, "Key"), between(item, "Size")) else { return Err("the host's listing makes no sense".into()) };
                all.extend(key.strip_prefix(&self.prefix).map(|k| Ok::<_, std::num::ParseIntError>((k.to_owned(), size.parse()?))).transpose()?);
            }
            next = between(&page, "NextContinuationToken").map(|t| t.replace("&amp;", "&"));
            if between(&page, "IsTruncated") != Some("true") || next.is_none() { return Ok(all); }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The examples of Amazon's documentation.
    #[test]
    fn signs_like_the_specification() {
        assert_eq!([0, 825_555_661].map(stamp), ["19700101T000000Z", "19960229T010101Z"]);
        let keys = ["AKIAIOSFODNN7EXAMPLE", "wJalrXUtnFEMI/K7MDENG/bPxRfiCYEXAMPLEKEY"].map(String::from);
        let bucket = Bucket::new("examplebucket", ureq::agent(), "https://examplebucket.s3.amazonaws.com", "us-east-1".into(), keys, None).unwrap();
        let headers = bucket.sign("GET", "/", "max-keys=2&prefix=J", &hex(&hash(b"")), &stamp(1_369_353_600));
        let signature = headers.iter().find(|h| h.0 == "authorization").unwrap().1.rsplit('=').next().unwrap().to_owned();
        assert_eq!(signature, "34b48302e7b5fa45bde8084f4b7868a86f0a534bc59db6670ed5711ef69dc6f7");
        assert_eq!((encode("a b/ü", true), encode("a/b", false)), ("a%20b/%C3%BC".into(), "a%2Fb".into()));
    }
}
