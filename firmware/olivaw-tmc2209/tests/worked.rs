//! The worked numbers of docs/derivations/05-steps.md, and the simulator's datagrams.
#![allow(clippy::unwrap_used, missing_docs)]

use olivaw_tmc2209::{
    CurrentSetting, ReplyError, crc8, current_scale, current_setting, parse_reply, read_request, reg, rms_ma,
    write,
};

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

#[test]
fn page_crc_and_datagram() {
    assert_eq!(crc8(&[0x05]), 0x69);
    assert_eq!(crc8(&[0x05, 0x00]), 0x18);
    assert_eq!(crc8(&[0x05, 0x00, 0x80]), 0x4F);
    assert_eq!(reg::gconf(true), 0x1C4);
    assert_eq!(
        write(0, reg::GCONF, 0x1C4),
        [0x05, 0x00, 0x80, 0x00, 0x00, 0x01, 0xC4, 0x16]
    );
    assert_eq!(read_request(1, reg::IFCNT), [0x05, 0x01, 0x02, 0x39]);
}

#[test]
fn page_current() {
    assert_eq!(
        current_setting(1000, 110),
        CurrentSetting {
            scale: 17,
            vsense: false
        }
    );
    assert_eq!(
        rms_ma(
            CurrentSetting {
                scale: 17,
                vsense: false
            },
            110
        ),
        994
    );
    assert_eq!(current_scale(600, 110, false), 10);
    assert_eq!(
        rms_ma(
            CurrentSetting {
                scale: 10,
                vsense: false
            },
            110
        ),
        607
    );
    assert!(current_setting(300, 110).vsense);
    assert_eq!(reg::chopconf(8, false), Some(0x1500_0053));
    assert_eq!(reg::ihold_irun(10, 17, 4), 0x4110A);
}

#[test]
fn microsteps_the_driver_does_not_have_are_refused() {
    for bad in [0, 3, 12, 512] {
        assert_eq!(reg::chopconf(bad, false), None);
    }
    assert_eq!(reg::mres(256), Some(0));
    assert_eq!(reg::mres(1), Some(8));
}

#[test]
fn a_damaged_reply_is_rejected() {
    let mut reply = [0x05, 0xFF, reg::IFCNT, 0, 0, 0, 7, 0];
    reply[7] = crc8(&reply[..7]);
    assert_eq!(parse_reply(reg::IFCNT, &reply), Ok(7));
    assert_eq!(parse_reply(reg::IOIN, &reply), Err(ReplyError::WrongRegister));
    assert_eq!(parse_reply(reg::IFCNT, &reply[..7]), Err(ReplyError::TooShort));
    for i in 0..8 {
        for bit in 0..8 {
            let mut bad = reply;
            bad[i] ^= 1 << bit;
            assert!(
                parse_reply(reg::IFCNT, &bad).is_err(),
                "flip of byte {i} bit {bit} was accepted"
            );
        }
    }
}

#[test]
fn matches_the_simulator() {
    let text = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../fixtures/tmc2209.json"
    ))
    .unwrap();
    let v: serde_json::Value = serde_json::from_str(&text).unwrap();
    let n = |x: &serde_json::Value| x.as_u64().unwrap();
    for w in v["writes"].as_array().unwrap() {
        assert_eq!(
            hex(&write(n(&w[0]) as u8, n(&w[1]) as u8, n(&w[2]) as u32)),
            w[3].as_str().unwrap()
        );
    }
    for r in v["reads"].as_array().unwrap() {
        assert_eq!(
            hex(&read_request(n(&r[0]) as u8, n(&r[1]) as u8)),
            r[2].as_str().unwrap()
        );
        let reply: Vec<u8> = (0..8)
            .map(|i| u8::from_str_radix(&r[4].as_str().unwrap()[2 * i..2 * i + 2], 16).unwrap())
            .collect();
        assert_eq!(parse_reply(n(&r[1]) as u8, &reply), Ok(n(&r[3]) as u32));
    }
    for c in v["currents"].as_array().unwrap() {
        let got = current_setting(n(&c[0]) as u16, n(&c[1]) as u16);
        assert_eq!(
            (u64::from(got.scale), got.vsense),
            (n(&c[2]), c[3].as_bool().unwrap()),
            "{c}"
        );
    }
    let s = current_setting(1000, 110);
    assert_eq!(u64::from(reg::gconf(true)), n(&v["gconf"]));
    assert_eq!(u64::from(reg::chopconf(8, s.vsense).unwrap()), n(&v["chopconf"]));
}
