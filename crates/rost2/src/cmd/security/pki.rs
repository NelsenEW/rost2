//! Keys, certificates and S/MIME signatures exactly as `sros2._utilities`
//! makes them with python-cryptography: ECDSA prime256v1 keys (PKCS#8 PEM),
//! X.509 v3 certificates with only a BasicConstraints extension, and
//! detached `multipart/signed` S/MIME (PKCS#7 SignedData, text mode).

use super::der::{self, Utc};
use anyhow::{Context, Result, bail};
use p256::SecretKey;
use p256::ecdsa::{Signature, SigningKey, signature::Signer};
use p256::elliptic_curve::sec1::ToSec1Point;
use p256::pkcs8::{DecodePrivateKey, EncodePrivateKey, LineEnding};
use sha2::{Digest, Sha256};
use std::path::Path;

const OID_ECDSA_SHA256: &str = "1.2.840.10045.4.3.2";
const OID_EC_PUBLIC_KEY: &str = "1.2.840.10045.2.1";
const OID_PRIME256V1: &str = "1.2.840.10045.3.1.7";
const OID_CN: &str = "2.5.4.3";
const OID_BASIC_CONSTRAINTS: &str = "2.5.29.19";
const OID_SHA256: &str = "2.16.840.1.101.3.4.2.1";
const OID_PKCS7_DATA: &str = "1.2.840.113549.1.7.1";
const OID_PKCS7_SIGNED: &str = "1.2.840.113549.1.7.2";
const OID_CONTENT_TYPE: &str = "1.2.840.113549.1.9.3";
const OID_MESSAGE_DIGEST: &str = "1.2.840.113549.1.9.4";
const OID_SIGNING_TIME: &str = "1.2.840.113549.1.9.5";
const OID_SMIME_CAPS: &str = "1.2.840.113549.1.9.15";
const OID_AES256_CBC: &str = "2.16.840.1.101.3.4.1.42";
const OID_AES192_CBC: &str = "2.16.840.1.101.3.4.1.22";
const OID_AES128_CBC: &str = "2.16.840.1.101.3.4.1.2";

pub fn urandom(n: usize) -> Result<Vec<u8>> {
    use std::io::Read;
    let mut b = vec![0u8; n];
    std::fs::File::open("/dev/urandom")
        .and_then(|mut f| f.read_exact(&mut b))
        .context("reading /dev/urandom")?;
    Ok(b)
}

pub fn generate_key() -> Result<SecretKey> {
    loop {
        let b = urandom(32)?;
        if let Ok(k) = SecretKey::from_slice(&b) {
            return Ok(k);
        }
    }
}

pub fn key_pem(k: &SecretKey) -> Result<String> {
    Ok(k.to_pkcs8_pem(LineEnding::LF).map_err(|e| anyhow::anyhow!("{e}"))?.to_string())
}

pub fn load_key(path: &Path) -> Result<SecretKey> {
    let s = std::fs::read_to_string(path).with_context(|| format!("[Errno 2] No such file or directory: '{}'", path.display()))?;
    if s.contains("BEGIN EC PRIVATE KEY") {
        SecretKey::from_sec1_pem(&s).map_err(|e| anyhow::anyhow!("invalid key {}: {e}", path.display()))
    } else {
        SecretKey::from_pkcs8_pem(&s).map_err(|e| anyhow::anyhow!("invalid key {}: {e}", path.display()))
    }
}

/// `x509.Name([NameAttribute(COMMON_NAME, cn)])`.
pub fn name_cn(cn: &str) -> Vec<u8> {
    der::seq(&[der::set(&[der::seq(&[der::oid(OID_CN), der::utf8(cn)])])])
}

fn sig_alg() -> Vec<u8> {
    der::seq(&[der::oid(OID_ECDSA_SHA256)])
}

fn ecdsa_sign(key: &SecretKey, msg: &[u8]) -> Vec<u8> {
    let sk = SigningKey::from(key);
    let sig: Signature = sk.sign(msg);
    sig.to_der().as_bytes().to_vec()
}

/// A parsed certificate (the fields the keystore needs).
pub struct Cert {
    pub der: Vec<u8>,
    /// Raw INTEGER TLV.
    pub serial: Vec<u8>,
    /// Raw Name TLVs.
    pub issuer: Vec<u8>,
    pub subject: Vec<u8>,
    pub not_before: Utc,
    pub not_after: Utc,
}

impl Cert {
    pub fn parse(der_bytes: &[u8]) -> Result<Cert> {
        let (cert, _) = der::read(der_bytes)?;
        let parts = der::children(cert.content)?;
        let Some(tbs) = parts.first() else { bail!("empty certificate") };
        let mut f = der::children(tbs.content)?;
        if f.first().is_some_and(|t| t.tag == 0xa0) {
            f.remove(0);
        }
        if f.len() < 6 {
            bail!("short TBSCertificate");
        }
        let validity = der::children(f[3].content)?;
        if validity.len() != 2 {
            bail!("bad validity");
        }
        Ok(Cert {
            der: der_bytes.to_vec(),
            serial: f[0].raw.to_vec(),
            issuer: f[2].raw.to_vec(),
            subject: f[4].raw.to_vec(),
            not_before: Utc::parse_der(&validity[0])?,
            not_after: Utc::parse_der(&validity[1])?,
        })
    }

    pub fn load(path: &Path) -> Result<Cert> {
        let s = std::fs::read_to_string(path).with_context(|| format!("[Errno 2] No such file or directory: '{}'", path.display()))?;
        Cert::parse(&der::unpem(&s, "CERTIFICATE")?)
    }

    pub fn pem(&self) -> String {
        der::pem("CERTIFICATE", &self.der)
    }
}

/// `sros2._utilities.build_key_and_cert`: a fresh key and a certificate
/// for it, signed by `ca` (issuer name + key) or self-signed.
pub fn build_key_and_cert(subject: &[u8], is_ca: bool, ca: Option<(&[u8], &SecretKey)>) -> Result<(Cert, SecretKey)> {
    let key = generate_key()?;
    let (issuer, ca_key) = match ca {
        Some((n, k)) => (n.to_vec(), k.clone()),
        None => (subject.to_vec(), key.clone()),
    };
    // x509.random_serial_number(): 20 random bytes >> 1.
    let mut serial = urandom(20)?;
    let mut carry = 0u8;
    for b in serial.iter_mut() {
        let next = *b & 1;
        *b = (*b >> 1) | (carry << 7);
        carry = next;
    }
    let now = Utc::now();
    let not_before = Utc::from_unix(now);
    let not_after = Utc::from_unix(now + 3650 * 86400);
    let bc = if is_ca {
        der::seq(&[der::boolean(true), der::small_int(1)])
    } else {
        der::seq(&[])
    };
    let mut ext = vec![der::oid(OID_BASIC_CONSTRAINTS)];
    if is_ca {
        ext.push(der::boolean(true));
    }
    ext.push(der::octets(&bc));
    let point = key.public_key().to_sec1_point(false);
    let spki = der::seq(&[
        der::seq(&[der::oid(OID_EC_PUBLIC_KEY), der::oid(OID_PRIME256V1)]),
        der::bitstring(point.as_bytes()),
    ]);
    let tbs = der::seq(&[
        der::ctx(0, &der::small_int(2)),
        der::uint(&serial),
        sig_alg(),
        issuer,
        der::seq(&[not_before.der(), not_after.der()]),
        subject.to_vec(),
        spki,
        der::ctx(3, &der::seq(&[der::seq(&ext)])),
    ]);
    let sig = ecdsa_sign(&ca_key, &tbs);
    let cert = der::seq(&[tbs, sig_alg(), der::bitstring(&sig)]);
    Ok((Cert::parse(&cert)?, key))
}

/// Text-mode S/MIME canonical form: MIME header + CRLF line endings.
fn canonicalize(data: &[u8]) -> Vec<u8> {
    let mut out = b"Content-Type: text/plain\r\n\r\n".to_vec();
    for (i, &c) in data.iter().enumerate() {
        if c == b'\n' && (i == 0 || data[i - 1] != b'\r') {
            out.push(b'\r');
        }
        out.push(c);
    }
    out
}

/// PKCS#7 detached signature over `content` (DER ContentInfo).
pub fn pkcs7_sign(cert: &Cert, key: &SecretKey, content: &[u8]) -> Vec<u8> {
    let digest = Sha256::digest(content);
    let sha256 = der::seq(&[der::oid(OID_SHA256), der::null()]);
    let attrs = vec![
        der::seq(&[der::oid(OID_CONTENT_TYPE), der::set(&[der::oid(OID_PKCS7_DATA)])]),
        der::seq(&[der::oid(OID_SIGNING_TIME), der::set(&[Utc::from_unix(Utc::now()).der()])]),
        der::seq(&[der::oid(OID_MESSAGE_DIGEST), der::set(&[der::octets(&digest)])]),
        der::seq(&[
            der::oid(OID_SMIME_CAPS),
            der::set(&[der::seq(&[OID_AES256_CBC, OID_AES192_CBC, OID_AES128_CBC].map(|o| der::seq(&[der::oid(o)])))]),
        ]),
    ];
    let mut attrs = attrs;
    attrs.sort();
    let attrs = attrs.concat();
    let sig = ecdsa_sign(key, &der::tlv(0x31, &attrs));
    let signer_info = der::seq(&[
        der::small_int(1),
        der::seq(&[cert.issuer.clone(), cert.serial.clone()]),
        sha256.clone(),
        der::tlv(0xa0, &attrs),
        sig_alg(),
        der::octets(&sig),
    ]);
    let signed_data = der::seq(&[
        der::small_int(1),
        der::set(&[sha256]),
        der::seq(&[der::oid(OID_PKCS7_DATA)]),
        der::ctx(0, &cert.der),
        der::set(&[signer_info]),
    ]);
    der::seq(&[der::oid(OID_PKCS7_SIGNED), der::ctx(0, &signed_data)])
}

/// `_sign_bytes`: S/MIME `multipart/signed` document (PKCS7 Text|Detached).
pub fn smime_sign(cert: &Cert, key: &SecretKey, content: &[u8]) -> Result<Vec<u8>> {
    let canon = canonicalize(content);
    let p7 = pkcs7_sign(cert, key, &canon);
    let r = u64::from_le_bytes(urandom(8)?.try_into().unwrap_or([0; 8])) % (i64::MAX as u64);
    let b = format!("==============={r:019}==");
    let mut out = format!(
        "MIME-Version: 1.0\r\nContent-Type: multipart/signed; protocol=\"application/x-pkcs7-signature\"; micalg=\"sha-256\"; boundary=\"{b}\"\r\n\r\nThis is an S/MIME signed message\r\n\r\n--{b}\r\n"
    )
    .into_bytes();
    out.extend_from_slice(&canon);
    out.extend_from_slice(
        format!(
            "\r\n--{b}\r\nContent-Type: application/x-pkcs7-signature; name=\"smime.p7s\"\r\nContent-Transfer-Encoding: base64\r\nContent-Disposition: attachment; filename=\"smime.p7s\"\r\n\r\n{}\r\n\r\n--{b}--\r\n",
            der::base64_lines(&p7, "\r\n")
        )
        .as_bytes(),
    );
    Ok(out)
}

/// `create_smime_signed_file`.
pub fn sign_file(cert_path: &Path, key_path: &Path, unsigned: &Path, signed: &Path) -> Result<()> {
    let cert = Cert::load(cert_path)?;
    let key = load_key(key_path)?;
    let content = std::fs::read(unsigned).with_context(|| format!("[Errno 2] No such file or directory: '{}'", unsigned.display()))?;
    std::fs::write(signed, smime_sign(&cert, &key, &content)?).with_context(|| format!("writing {}", signed.display()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cert_roundtrip_and_signature() {
        let (ca, ca_key) = build_key_and_cert(&name_cn("sros2CA"), true, None).unwrap();
        assert_eq!(ca.subject, ca.issuer);
        // 3650 days are two or three days short of ten years
        assert!((9..=10).contains(&(ca.not_after.y - ca.not_before.y)));
        let (leaf, _) = build_key_and_cert(&name_cn("/a/b"), false, Some((&ca.subject, &ca_key))).unwrap();
        assert_eq!(leaf.issuer, ca.subject);
        let pem = leaf.pem();
        let back = Cert::parse(&der::unpem(&pem, "CERTIFICATE").unwrap()).unwrap();
        assert_eq!(back.der, leaf.der);
        let s = smime_sign(&ca, &ca_key, b"<a>\n</a>\n").unwrap();
        let s = String::from_utf8(s).unwrap();
        assert!(s.contains("\r\nContent-Type: text/plain\r\n\r\n<a>\r\n</a>\r\n\r\n--"));
        assert!(key_pem(&ca_key).unwrap().starts_with("-----BEGIN PRIVATE KEY-----\n"));
    }
}
