//! Pluggable disk backends for INT 13h, plus an in-memory floppy/hard-disk image.

use alloc::vec::Vec;

/// Size of a sector in bytes (the BIOS only handles 512-byte sectors).
pub const SECTOR: usize = 512;

/// Cylinder/head/sector geometry of a disk.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Geometry {
    /// Number of cylinders (tracks per side).
    pub cylinders: u16,
    /// Number of heads (sides).
    pub heads: u8,
    /// Sectors per track (1-based sector numbers up to this value).
    pub sectors: u8,
}

impl Geometry {
    /// Total sectors.
    pub fn total_sectors(&self) -> u32 {
        self.cylinders as u32 * self.heads as u32 * self.sectors as u32
    }

    /// Geometry of a standard floppy disk image of `len` bytes (160K, 180K, 320K, 360K, 720K,
    /// 1.2M, 1.44M, 1.68M DMF, 2.88M). Larger or unknown sizes are treated as a hard disk
    /// with 16 heads and 63 sectors per track (cylinders capped at 1024).
    pub fn from_image_size(len: usize) -> Geometry {
        let (c, h, s) = match len {
            163_840 => (40, 1, 8),
            184_320 => (40, 1, 9),
            327_680 => (40, 2, 8),
            368_640 => (40, 2, 9),
            737_280 => (80, 2, 9),
            1_228_800 => (80, 2, 15),
            1_474_560 => (80, 2, 18),
            1_720_320 => (80, 2, 21),
            2_949_120 => (80, 2, 36),
            _ => {
                let cyl = (len / (16 * 63 * SECTOR)).clamp(1, 1024);
                return Geometry {
                    cylinders: cyl as u16,
                    heads: 16,
                    sectors: 63,
                };
            }
        };
        Geometry {
            cylinders: c,
            heads: h,
            sectors: s,
        }
    }

    /// CMOS-style floppy drive type for INT 13h AH=08h `BL`: 1 = 360K, 2 = 1.2M, 3 = 720K,
    /// 4 = 1.44M, 5 = 2.88M (the closest type that holds this geometry).
    pub fn floppy_type(&self) -> u8 {
        match (self.cylinders, self.sectors) {
            (..=40, _) => 1,
            (_, ..=9) => 3,
            (_, ..=15) => 2,
            (_, ..=18) => 4,
            _ => 5,
        }
    }

    /// Convert CHS (sector is 1-based) to a logical sector number; `None` if out of range.
    pub fn lba(&self, cyl: u16, head: u8, sector: u8) -> Option<u32> {
        if cyl >= self.cylinders || head >= self.heads || sector == 0 || sector > self.sectors {
            return None;
        }
        Some((cyl as u32 * self.heads as u32 + head as u32) * self.sectors as u32 + (sector as u32 - 1))
    }
}

/// Why a disk operation failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DiskError {
    /// Sector does not exist.
    NotFound,
    /// The medium is write protected.
    WriteProtected,
    /// Any other failure (I/O error).
    Failed,
}

/// A block device behind an INT 13h drive number (`00h`, `01h` floppies, `80h`… hard disks).
pub trait DiskBackend {
    /// CHS geometry reported to programs.
    fn geometry(&self) -> Geometry;
    /// Read the sector with logical number `lba` into `buf`.
    fn read_sector(&mut self, lba: u32, buf: &mut [u8; SECTOR]) -> Result<(), DiskError>;
    /// Write the sector with logical number `lba`.
    fn write_sector(&mut self, lba: u32, buf: &[u8; SECTOR]) -> Result<(), DiskError>;
    /// Whether the medium has been changed since the last query (INT 13h AH=16h). Default `false`.
    fn changed(&mut self) -> bool {
        false
    }
}

/// A disk held entirely in memory. Floppy sizes get the standard geometry
/// ([`Geometry::from_image_size`]); use [`ImageDisk::bytes`] to save it back.
#[derive(Clone, Debug)]
pub struct ImageDisk {
    data: Vec<u8>,
    geometry: Geometry,
    write_protected: bool,
}

impl ImageDisk {
    /// Wrap an image. Returns `None` if it is empty or not a multiple of 512 bytes.
    pub fn new(data: Vec<u8>) -> Option<ImageDisk> {
        if data.is_empty() || data.len() % SECTOR != 0 {
            return None;
        }
        let geometry = Geometry::from_image_size(data.len());
        Some(ImageDisk {
            data,
            geometry,
            write_protected: false,
        })
    }

    /// A blank (zero-filled) image of `len` bytes (rounded up to whole sectors).
    pub fn blank(len: usize) -> ImageDisk {
        let len = ((len + SECTOR - 1) / SECTOR).max(1) * SECTOR;
        ImageDisk::new(alloc::vec![0; len]).expect("whole sectors")
    }

    /// Read an image file (needs the `std` feature).
    #[cfg(feature = "std")]
    pub fn from_file(path: impl AsRef<std::path::Path>) -> std::io::Result<ImageDisk> {
        let data = std::fs::read(path)?;
        ImageDisk::new(data)
            .ok_or_else(|| std::io::Error::new(std::io::ErrorKind::InvalidData, "image size is not a multiple of 512"))
    }

    /// Override the CHS geometry (must cover the image).
    pub fn with_geometry(mut self, g: Geometry) -> ImageDisk {
        self.geometry = g;
        self
    }

    /// Make writes fail with [`DiskError::WriteProtected`].
    pub fn write_protected(mut self, on: bool) -> ImageDisk {
        self.write_protected = on;
        self
    }

    /// The image bytes.
    pub fn bytes(&self) -> &[u8] {
        &self.data
    }

    /// Take the image bytes back.
    pub fn into_bytes(self) -> Vec<u8> {
        self.data
    }
}

impl DiskBackend for ImageDisk {
    fn geometry(&self) -> Geometry {
        self.geometry
    }
    fn read_sector(&mut self, lba: u32, buf: &mut [u8; SECTOR]) -> Result<(), DiskError> {
        let o = lba as usize * SECTOR;
        let src = self.data.get(o..o + SECTOR).ok_or(DiskError::NotFound)?;
        buf.copy_from_slice(src);
        Ok(())
    }
    fn write_sector(&mut self, lba: u32, buf: &[u8; SECTOR]) -> Result<(), DiskError> {
        if self.write_protected {
            return Err(DiskError::WriteProtected);
        }
        let o = lba as usize * SECTOR;
        let dst = self.data.get_mut(o..o + SECTOR).ok_or(DiskError::NotFound)?;
        dst.copy_from_slice(buf);
        Ok(())
    }
}
