//! Plain columns as bytes, to cross between two WebAssembly memories.
use bytemuck::Pod;

pub fn put<T: Pod>(out: &mut Vec<u8>, column: &[T]) {
    out.extend((column.len() as u32).to_le_bytes());
    out.extend_from_slice(bytemuck::cast_slice(column));
}

/// Takes the next column off the front.
pub fn take<T: Pod>(bytes: &mut &[u8]) -> Option<Vec<T>> {
    let (count, rest) = bytes.split_first_chunk()?;
    let count = u32::from_le_bytes(*count) as usize;
    let (column, rest) = rest.split_at_checked(count.checked_mul(size_of::<T>())?)?;
    let mut out = vec![T::zeroed(); count];
    bytemuck::cast_slice_mut(&mut out).copy_from_slice(column);
    *bytes = rest;
    Some(out)
}
