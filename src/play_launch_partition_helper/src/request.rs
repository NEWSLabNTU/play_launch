//! What a caller can ask for: numbers, never a name or a path.

use std::collections::BTreeSet;

/// Longest request line, newline included.
pub const MAX_LINE: usize = 4096;
/// Above the most CPUs a Linux kernel can be built for.
const CPU_LIMIT: u32 = 8192;
/// Partitions one user can have at once.
pub const PER_USER: u32 = 16;

/// `create <cpu>,<cpu>,...`, without its newline.
pub fn create(line: &[u8]) -> Result<BTreeSet<u32>, String> {
    std::str::from_utf8(line)
        .ok()
        .and_then(|l| l.strip_prefix("create "))
        .ok_or("not a request")?
        .split(',')
        .map(|c| number(c).filter(|&c| c < CPU_LIMIT))
        .collect::<Option<_>>()
        .ok_or_else(|| "not a list of CPU numbers".to_string())
}

/// Which of the user's partitions to join.
pub fn partition_number(text: &str) -> Option<u32> {
    number(text).filter(|&n| n < PER_USER)
}

/// Digits only: `u32::from_str` also takes a `+`.
fn number(s: &str) -> Option<u32> {
    (!s.is_empty() && s.bytes().all(|b| b.is_ascii_digit()))
        .then(|| s.parse().ok())
        .flatten()
}

/// A list as the kernel writes it: `0-3,7`.
pub fn kernel_list(text: &str) -> Option<BTreeSet<u32>> {
    let mut out = BTreeSet::new();
    for part in text.trim().split(',').filter(|p| !p.is_empty()) {
        let (from, to) = part.split_once('-').unwrap_or((part, part));
        let (from, to) = (number(from)?, number(to)?);
        if to >= CPU_LIMIT {
            return None;
        }
        out.extend(from..=to);
    }
    Some(out)
}

pub fn list(cpus: &BTreeSet<u32>) -> String {
    let cpus: Vec<String> = cpus.iter().map(u32::to_string).collect();
    cpus.join(",")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_list_of_cpus_and_nothing_else() {
        assert_eq!(create(b"create 6,4,4"), Ok(BTreeSet::from([4, 6])));
        for bad in [
            "",
            "create",
            "create ",
            "create  4",
            "create 4,",
            "create ,4",
            "create 4-6",
            "create -1",
            "create +4",
            "create 4 ",
            "create 8192",
            "create 99999999999",
            "create ../4",
            "create 4/..",
            "create 4\0",
            "create 4\n5",
            "CREATE 4",
            "create\t4",
            "add 1",
            "remove 1",
        ] {
            assert!(create(bad.as_bytes()).is_err(), "accepted {bad:?}");
        }
        assert!(create(b"create \xff").is_err());
    }

    #[test]
    fn a_partition_is_a_small_number() {
        assert_eq!(partition_number("0"), Some(0));
        for bad in [
            "",
            "16",
            "-1",
            "+1",
            " 1",
            "1/..",
            "../0",
            "0/cgroup.procs",
            "4294967296",
        ] {
            assert_eq!(partition_number(bad), None, "{bad:?}");
        }
    }

    /// Random lines, from the bytes most likely to confuse it. Whatever is
    /// accepted comes back out as digits and commas alone.
    #[test]
    fn random_lines_never_bring_more_than_numbers() {
        const BYTES: &[u8] = b"0123456789,,,  -+./\0\n\t\xffcreate";
        let mut x: u64 = 0x9e3779b97f4a7c15;
        let mut next = move || {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            x as usize
        };
        let mut accepted = 0;
        for _ in 0..300_000 {
            let mut line = [&b""[..], b"create "][next() % 2].to_vec();
            for _ in 0..next() % 12 {
                line.push(BYTES[next() % BYTES.len()]);
            }
            if let Ok(cpus) = create(&line) {
                accepted += 1;
                let text = list(&cpus);
                assert!(!text.is_empty());
                assert!(text.bytes().all(|b| b.is_ascii_digit() || b == b','));
            }
        }
        assert!(accepted > 1000, "only {accepted} were valid");
    }

    #[test]
    fn kernel_lists() {
        assert_eq!(kernel_list("0-2,7\n"), Some(BTreeSet::from([0, 1, 2, 7])));
        assert_eq!(kernel_list("\n"), Some(BTreeSet::new()));
        assert_eq!(kernel_list("0-99999999"), None);
        assert_eq!(kernel_list("x"), None);
    }
}
