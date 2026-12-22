//! Raw LZ4 blocks (`compdat\0` UISV payloads and channel rasters).

fn length(input: &mut &[u8], mut n: usize) -> Option<usize> {
    if n == 15 {
        loop {
            let (&b, rest) = input.split_first()?;
            *input = rest;
            n = n.checked_add(b as usize)?;
            if b != 255 {
                break;
            }
        }
    }
    Some(n)
}

/// Decodes one block into `out`, returning the decoded length, or `None` for
/// a malformed block or one larger than `out`.
pub fn unpack(mut input: &[u8], out: &mut [u8]) -> Option<usize> {
    let mut n = 0;
    while let Some((&token, rest)) = input.split_first() {
        input = rest;
        let size = length(&mut input, (token >> 4) as usize)?;
        let literals = input.get(..size)?;
        input = &input[size..];
        out.get_mut(n..)?.get_mut(..size)?.copy_from_slice(literals);
        n += size;
        if input.is_empty() {
            break;
        }
        let offset = u16::from_le_bytes([*input.first()?, *input.get(1)?]) as usize;
        input = &input[2..];
        let count = length(&mut input, (token & 15) as usize)?.checked_add(4)?;
        if offset == 0 || offset > n || count > out.len() - n {
            return None;
        }
        // Overlapping matches repeat the prefix just written; double the
        // copied prefix each step so long runs take logarithmic copies.
        if offset >= count {
            out.copy_within(n - offset..n - offset + count, n);
        } else if offset == 1 {
            let byte = out[n - 1];
            out[n..n + count].fill(byte);
        } else {
            let mut done = 0;
            while done < count {
                let take = (offset + done).min(count - done);
                out.copy_within(n - offset..n - offset + take, n + done);
                done += take;
            }
        }
        n += count;
    }
    Some(n)
}

#[cfg(test)]
mod tests {
    use super::unpack;

    #[test]
    fn decodes_literals_and_overlapping_matches() {
        // "abc" then a 9-byte match at offset 3 ("abcabcabc"), then "!".
        let block = [0x35, b'a', b'b', b'c', 3, 0, 0x10, b'!'];
        let mut out = [0; 32];
        let n = unpack(&block, &mut out).unwrap();
        assert_eq!(&out[..n], b"abcabcabcabc!");
    }

    #[test]
    fn rejects_bad_offsets_and_small_outputs() {
        assert_eq!(unpack(&[0x10, b'a', 5, 0], &mut [0; 16]), None);
        assert_eq!(unpack(&[0x30, b'a', b'b', b'c'], &mut [0; 2]), None);
    }
}
