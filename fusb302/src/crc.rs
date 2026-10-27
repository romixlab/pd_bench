//! USB PD CRC-32 (USB PD 3.2 §5.6.2): polynomial 0x04C11DB7, initial value 0xFFFFFFFF, bits in and out reflected,
//! result inverted; the same as CRC-32/ISO-HDLC (Ethernet). The FUSB302 stores the received CRC in the RX FIFO after
//! the payload (§BMC Power Delivery), least significant byte first, as it came off the wire.

/// CRC-32 of a header + data objects, as it is sent on the wire (little endian).
pub fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &b in bytes {
        crc ^= u32::from(b);
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
        }
    }
    !crc
}

#[cfg(test)]
mod tests {
    use super::crc32;

    #[test]
    fn check_value() {
        // CRC-32/ISO-HDLC check value.
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    }

    #[test]
    fn pd_spec_residue() {
        // USB PD 3.2 §5.6.2 demo: the CRC over data + transmitted CRC leaves the residue 0xC704DD7B in the spec's
        // MSB-first register; in reflected, inverted form (what crc32() returns) that is 0x2144DF1C.
        let data = [0x01u8, 0x01];
        let crc = crc32(&data).to_le_bytes();
        let all = [data[0], data[1], crc[0], crc[1], crc[2], crc[3]];
        assert_eq!(crc32(&all), 0x2144_DF1C);
    }
}
