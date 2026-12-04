//! Fixed-layout little-endian records, read in place from a byte slice.
//!
//! Every on-disk record is a plain sequence of little-endian fields with no implicit padding: the
//! [`record!`](crate::record) macro declares the Rust struct, its byte size (checked at compile time) and the
//! field order. A [`Records`] view reads record `i` straight out of the (memory-mapped) file bytes: there is no
//! parse step, only a bounds check done once when the view is made.

/// A little-endian scalar or array that has a fixed byte size.
pub trait Le: Sized + Copy {
    /// Size in bytes.
    const SIZE: usize;
    /// Read from the start of `b` (`b.len() >= SIZE`).
    fn get(b: &[u8]) -> Self;
    /// Write to the start of `b` (`b.len() >= SIZE`).
    fn put(&self, b: &mut [u8]);
}

macro_rules! le_int {
    ($($t:ty),*) => {$(
        impl Le for $t {
            const SIZE: usize = core::mem::size_of::<$t>();
            #[inline]
            fn get(b: &[u8]) -> Self {
                let mut a = [0u8; core::mem::size_of::<$t>()];
                a.copy_from_slice(&b[..core::mem::size_of::<$t>()]);
                <$t>::from_le_bytes(a)
            }
            #[inline]
            fn put(&self, b: &mut [u8]) {
                b[..core::mem::size_of::<$t>()].copy_from_slice(&self.to_le_bytes());
            }
        }
    )*};
}
le_int!(u8, i8, u16, i16, u32, i32, u64, i64, f32);

impl<T: Le + Default, const N: usize> Le for [T; N] {
    const SIZE: usize = T::SIZE * N;
    #[inline]
    fn get(b: &[u8]) -> Self {
        core::array::from_fn(|i| T::get(&b[i * T::SIZE..]))
    }
    #[inline]
    fn put(&self, b: &mut [u8]) {
        for (i, v) in self.iter().enumerate() {
            v.put(&mut b[i * T::SIZE..]);
        }
    }
}

/// A fixed-size on-disk record.
pub trait Record: Sized + Copy + 'static {
    /// Size in bytes on disk.
    const SIZE: usize;
    /// Read from the start of `b` (`b.len() >= SIZE`).
    fn read(b: &[u8]) -> Self;
    /// Write to the start of `b` (`b.len() >= SIZE`).
    fn write(&self, b: &mut [u8]);
    /// Append the record's bytes to `out`.
    fn push_to(&self, out: &mut Vec<u8>) {
        let at = out.len();
        out.resize(at + Self::SIZE, 0);
        self.write(&mut out[at..]);
    }
}

/// Declares a fixed-layout little-endian record: `record! { pub struct Name(SIZE) { field: Type, ... } }`.
///
/// Fields are laid out in declaration order with no padding; the sum of the field sizes must equal `SIZE`
/// (a compile-time assertion). Reserved fields must be written as zero.
#[macro_export]
macro_rules! record {
    ($(#[$m:meta])* pub struct $name:ident($size:expr) { $($(#[$fm:meta])* $f:ident : $t:ty),* $(,)? }) => {
        $(#[$m])*
        #[derive(Clone, Copy, Debug, Default, PartialEq)]
        pub struct $name { $($(#[$fm])* pub $f: $t),* }
        const _: () = assert!(0 $(+ <$t as $crate::le::Le>::SIZE)* == $size, "record size mismatch");
        impl $crate::le::Record for $name {
            const SIZE: usize = $size;
            #[inline]
            #[allow(unused_assignments)]
            fn read(b: &[u8]) -> Self {
                let mut o = 0usize;
                $( let $f = <$t as $crate::le::Le>::get(&b[o..]); o += <$t as $crate::le::Le>::SIZE; )*
                Self { $($f),* }
            }
            #[inline]
            #[allow(unused_assignments)]
            fn write(&self, b: &mut [u8]) {
                let mut o = 0usize;
                $( $crate::le::Le::put(&self.$f, &mut b[o..]); o += <$t as $crate::le::Le>::SIZE; )*
            }
        }
    };
}

macro_rules! plain_record {
    ($($t:ty),*) => {$(
        impl Record for $t {
            const SIZE: usize = <$t as Le>::SIZE;
            #[inline]
            fn read(b: &[u8]) -> Self {
                <$t as Le>::get(b)
            }
            #[inline]
            fn write(&self, b: &mut [u8]) {
                Le::put(self, b)
            }
        }
    )*};
}
// Plain scalars and vectors used as records: indices, quantised vertices, float vertices, triangles, flags.
plain_record!(u8, u16, u32, [u16; 3], [u32; 3], [f32; 3]);

/// A bounds-checked view of `len` consecutive records of type `T`, read in place.
#[derive(Clone, Copy, Debug)]
pub struct Records<'a, T: Record> {
    bytes: &'a [u8],
    _t: core::marker::PhantomData<T>,
}

impl<'a, T: Record + 'a> Records<'a, T> {
    /// A view of `count` records at the start of `bytes`; `None` if the bytes are too short.
    pub fn new(bytes: &'a [u8], count: usize) -> Option<Self> {
        let n = count.checked_mul(T::SIZE)?;
        Some(Self { bytes: bytes.get(..n)?, _t: core::marker::PhantomData })
    }
    /// An empty view.
    pub fn empty() -> Self {
        Self { bytes: &[], _t: core::marker::PhantomData }
    }
    /// Number of records.
    pub fn len(&self) -> usize {
        self.bytes.len() / T::SIZE
    }
    /// Whether the view is empty.
    pub fn is_empty(&self) -> bool {
        self.bytes.is_empty()
    }
    /// Record `i`, or `None` past the end.
    pub fn get(&self, i: usize) -> Option<T> {
        let o = i.checked_mul(T::SIZE)?;
        if o + T::SIZE > self.bytes.len() {
            return None;
        }
        Some(T::read(&self.bytes[o..]))
    }
    /// The raw bytes behind the view.
    pub fn bytes(&self) -> &'a [u8] {
        self.bytes
    }
    /// Iterate the records in order.
    pub fn iter(&self) -> impl ExactSizeIterator<Item = T> + 'a {
        self.bytes.chunks_exact(T::SIZE).map(T::read)
    }
    /// Copy every record into a vector.
    pub fn to_vec(&self) -> Vec<T> {
        self.iter().collect()
    }
}

/// Append records to `out`.
pub fn push_all<T: Record>(out: &mut Vec<u8>, items: &[T]) {
    out.reserve(items.len() * T::SIZE);
    for it in items {
        it.push_to(out);
    }
}

/// Pad `out` with zeros up to a multiple of `align`.
pub fn pad_to(out: &mut Vec<u8>, align: usize) {
    let n = out.len().next_multiple_of(align);
    out.resize(n, 0);
}

/// Read a little-endian scalar at `off`, `None` if out of bounds.
pub fn get_at<T: Le>(b: &[u8], off: usize) -> Option<T> {
    let end = off.checked_add(T::SIZE)?;
    b.get(off..end).map(T::get)
}

/// A fixed-size, zero-padded ASCII / UTF-8 name field.
pub fn name_bytes<const N: usize>(s: &str) -> [u8; N] {
    let mut a = [0u8; N];
    let b = s.as_bytes();
    let n = b.len().min(N);
    a[..n].copy_from_slice(&b[..n]);
    a
}

/// The string in a zero-padded name field (lossy on invalid UTF-8).
pub fn name_str(a: &[u8]) -> String {
    let n = a.iter().position(|&c| c == 0).unwrap_or(a.len());
    String::from_utf8_lossy(&a[..n]).into_owned()
}

#[cfg(test)]
mod tests {
    use super::*;

    crate::record! {
        /// test record
        pub struct T1(16) { a: u32, b: [u16; 3], c: u8, d: i8, e: f32 }
    }

    #[test]
    fn record_round_trip() {
        let t = T1 { a: 0xDEADBEEF, b: [1, 2, 0xFFFF], c: 7, d: -3, e: 1.5 };
        let mut v = Vec::new();
        t.push_to(&mut v);
        assert_eq!(v.len(), 16);
        assert_eq!(&v[..4], &[0xEF, 0xBE, 0xAD, 0xDE]);
        let r = Records::<T1>::new(&v, 1).unwrap();
        assert_eq!(r.get(0), Some(t));
        assert_eq!(r.get(1), None);
        assert!(Records::<T1>::new(&v, 2).is_none());
    }
}
