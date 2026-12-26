use super::*;

#[test]
fn packets_pack_offset_status_and_size() {
    let p = Packet::new(1.5, MAX_OFFSET, (1 << 25) - 1, Status::Unsupported);
    assert_eq!((p.offset(), p.size(), p.status()), (MAX_OFFSET, (1 << 25) - 1, Status::Unsupported));
    let p = Packet::new(0.0, 12345, 18, Status::Empty);
    assert_eq!((p.offset(), p.size(), p.status()), (12345, 18, Status::Empty));
}

#[test]
fn series_commit_and_rollback() {
    let mut s = Lists::<u8>::default();
    s.stage(1).unwrap();
    s.stage(2).unwrap();
    s.commit(0.0, ());
    s.stage(3).unwrap();
    s.rollback();
    s.commit(1.0, ());
    assert_eq!((s.items(0), s.items(1)), (&[1, 2][..], &[][..]));
    assert_eq!(s.sample(1.4), Some(1));
    assert_eq!(s.sample(1.5), None);
    assert_eq!(s.index_at(-1.0), None);
}

#[test]
fn columns_keep_groups_contiguous_across_chunks() {
    let mut c = Column::<u64>::default();
    let cap = Column::<u64>::CAP;
    for i in 0..cap - 2 {
        c.push(i as u64);
    }
    let mut start = c.len();
    for v in [7, 8, 9, 10] {
        c.push_group(&mut start, v).unwrap();
    }
    assert_eq!((start, c.slice(start, 4)), (cap, &[7, 8, 9, 10][..]));
    assert_eq!(c.get(cap - 3), Some(&(cap as u64 - 3)));
    assert_eq!(c.get(cap - 2), None);
    c.truncate(cap - 2);
    assert_eq!(c.len(), cap - 2);
    let mut sorted = Column::<u64>::default();
    for i in 0..2 * cap + 5 {
        assert_eq!(sorted.push(i as u64), i);
    }
    assert_eq!(sorted.partition_point(|&v| v < cap as u64 + 3), cap + 3);
    assert_eq!(sorted.partition_point(|_| true), 2 * cap + 5);
    let (mut g, mut start) = (Column::<u64>::default(), 0);
    assert!((0..cap).all(|i| g.push_group(&mut start, i as u64).is_some()));
    assert!(g.push_group(&mut start, 0).is_none());
}

#[test]
fn blobs_never_move() {
    let mut b = Blobs::default();
    let a = b.add(&[1; 1000]);
    let big = b.add(&vec![2; 600 << 10]);
    let c = b.add(&[3; 10]);
    assert_eq!(b.get(a), Some(&[1; 1000][..]));
    assert_eq!(b.get(big).unwrap().len(), 600 << 10);
    assert_eq!(b.get(c), Some(&[3; 10][..]));
}
