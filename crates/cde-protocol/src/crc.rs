//! crc16 used by every codrone frame. it's the plain ccitt / xmodem flavour:
//! poly 0x1021, start 0x0000, no bit reflection, no final xor. computed over
//! the 4 header bytes plus the payload, sent little endian after the payload.

const POLY: u16 = 0x1021;

// 256 entry lookup table, built at compile time from the polynomial
const TABLE: [u16; 256] = build_table();

const fn build_table() -> [u16; 256] {
    let mut table = [0u16; 256];
    let mut i = 0;
    while i < 256 {
        let mut crc = (i as u16) << 8;
        let mut bit = 0;
        while bit < 8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ POLY
            } else {
                crc << 1
            };
            bit += 1;
        }
        table[i] = crc;
        i += 1;
    }
    table
}

/// crc16 over a whole buffer, starting from 0
pub fn crc16(data: &[u8]) -> u16 {
    crc16_update(0, data)
}

/// feeds more bytes into a running crc (same result as hashing everything at once)
pub fn crc16_update(crc: u16, data: &[u8]) -> u16 {
    data.iter().fold(crc, |crc, &byte| {
        let index = ((crc >> 8) ^ byte as u16) & 0xFF;
        (crc << 8) ^ TABLE[index as usize]
    })
}
