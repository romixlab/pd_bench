//! Decode, JSON round trip and merge order, against messages built with usbpd's own types (USB PD 3.2 Sec.
//! 6.2.1.1 header, Sec. 6.4 data messages), the same way [`fusb302`'s simulator tests build wire bytes.

use pd_log::{Decoder, Direction, Line, Outcome, RawFrame, Record, Sop, Source};
use usbpd::protocol_layer::message::Payload;
use usbpd::protocol_layer::message::data::Data;
use usbpd::protocol_layer::message::data::request::PowerSource;
use usbpd::protocol_layer::message::data::source_capabilities::{
    Augmented, FixedSupply, PowerDataObject, SprProgrammablePowerSupply,
};
use usbpd::protocol_layer::message::header::{ControlMessageType, DataMessageType, MessageType};

/// Header bits per USB PD 3.2 Sec. 6.2.1.1: message_type @0..4, spec revision (3.x) @6..7, message_id @9..11,
/// num_objects @12..14.
fn header_bits(message_type: u8, num_objects: u8, message_id: u8) -> u16 {
    u16::from(message_type) | ((u16::from(num_objects)) << 12) | ((u16::from(message_id)) << 9) | (0b10 << 6)
}

fn control_bytes(message_type: ControlMessageType, message_id: u8) -> Vec<u8> {
    header_bits(message_type as u8, 0, message_id).to_le_bytes().to_vec()
}

fn data_bytes(message_type: DataMessageType, message_id: u8, pdos: &[u32]) -> Vec<u8> {
    let mut bytes = header_bits(message_type as u8, pdos.len() as u8, message_id)
        .to_le_bytes()
        .to_vec();
    for pdo in pdos {
        bytes.extend_from_slice(&pdo.to_le_bytes());
    }
    bytes
}

fn record(source: &str, direction: Direction, host_time_us: u64, bytes: &[u8]) -> Record {
    Record {
        source: Source::new(source),
        direction,
        sop: Sop::Sop,
        device_time_us: None,
        host_time_us,
        outcome: Outcome::Ok,
        raw: RawFrame::new(bytes).expect("test fixture fits MAX_PAYLOAD"),
    }
}

/// vSafe5V fixed PDO (3 A) followed by a PPS PDO (3.3-11 V, 3 A): a Source_Capabilities with fixed + PPS, as the
/// done-criterion asks for.
fn source_caps_pdos() -> [u32; 2] {
    let fixed = FixedSupply::v_safe_5v(300).0;
    let pps = SprProgrammablePowerSupply::default()
        .with_raw_max_voltage(110) // 11.0 V in 100 mV units
        .with_raw_min_voltage(33) // 3.3 V in 100 mV units
        .with_raw_max_current(60) // 3.0 A in 50 mA units
        .0;
    [fixed, pps]
}

#[test]
fn decodes_source_capabilities_fixed_and_pps() {
    let caps = source_caps_pdos();
    let bytes = data_bytes(DataMessageType::SourceCapabilities, 0, &caps);
    let r = record("report", Direction::Rx, 1000, &bytes);

    let mut decoder = Decoder::new();
    let message = decoder.decode(&r).expect("decodes");

    let Some(Payload::Data(Data::SourceCapabilities(caps))) = &message.payload else {
        panic!("expected Source_Capabilities, got {:?}", message.payload);
    };
    let pdos = caps.pdos();
    assert_eq!(pdos.len(), 2);
    assert!(matches!(pdos[0], PowerDataObject::FixedSupply(f) if f.voltage().value > 0));
    assert!(matches!(pdos[1], PowerDataObject::Augmented(Augmented::Spr(_))));
}

#[test]
fn decodes_request_pdo_kind_from_prior_source_capabilities() {
    let caps = source_caps_pdos();
    let caps_bytes = data_bytes(DataMessageType::SourceCapabilities, 0, &caps);
    let caps_record = record("report", Direction::Rx, 1000, &caps_bytes);

    // RDO requesting object position 1 (the vSafe5V fixed PDO), 3 A.
    let rdo = usbpd::protocol_layer::message::data::request::FixedVariableSupply(0)
        .with_object_position(1)
        .with_raw_operating_current(300)
        .with_raw_max_operating_current(300)
        .with_no_usb_suspend(true)
        .with_usb_communications_capable(true)
        .0;
    let request_bytes = data_bytes(DataMessageType::Request, 1, &[rdo]);
    let request_record = record("report", Direction::Tx, 2000, &request_bytes);

    let mut decoder = Decoder::new();
    decoder.decode(&caps_record).expect("Source_Capabilities decodes");
    let message = decoder.decode(&request_record).expect("Request decodes");

    let Some(Payload::Data(Data::Request(PowerSource::FixedVariableSupply(fv)))) = &message.payload else {
        panic!(
            "expected a resolved FixedVariableSupply request (needs the prior Source_Capabilities), got {:?}",
            message.payload
        );
    };
    assert_eq!(fv.object_position(), 1);
}

#[test]
fn decodes_accept_ps_rdy_good_crc_soft_reset() {
    let mut decoder = Decoder::new();
    for (message_type, expect) in [
        (ControlMessageType::Accept, ControlMessageType::Accept),
        (ControlMessageType::PsRdy, ControlMessageType::PsRdy),
        (ControlMessageType::GoodCRC, ControlMessageType::GoodCRC),
        (ControlMessageType::SoftReset, ControlMessageType::SoftReset),
    ] {
        let bytes = control_bytes(message_type, 0);
        let r = record("portwright", Direction::Rx, 3000, &bytes);
        let message = decoder.decode(&r).expect("control message decodes");
        assert!(message.payload.is_none(), "control messages carry no payload");
        assert!(matches!(message.header.message_type(), MessageType::Control(t) if t == expect));
    }
}

#[test]
fn json_round_trip_keeps_raw_bytes_and_redecodes() {
    let caps = source_caps_pdos();
    let bytes = data_bytes(DataMessageType::SourceCapabilities, 0, &caps);
    let r = record("report", Direction::Rx, 1234, &bytes);

    let mut decoder = Decoder::new();
    let line = Line::decode(r, &mut decoder);

    let mut buf = Vec::new();
    pd_log::write_line(&mut buf, &line).expect("writes");
    assert_eq!(buf.last(), Some(&b'\n'), "one line, newline-terminated");

    let read_back: Vec<Line> = pd_log::read_lines(buf.as_slice())
        .collect::<Result<_, _>>()
        .expect("reads");
    assert_eq!(read_back.len(), 1);
    let round_tripped = &read_back[0];
    assert_eq!(round_tripped.record.raw.as_slice(), bytes.as_slice());
    assert_eq!(round_tripped.record.source.as_str(), "report");
    assert_eq!(round_tripped.record.host_time_us, 1234);

    // Old logs re-decode: a fresh decoder, from the raw bytes alone, gets the same message.
    let mut fresh = Decoder::new();
    let redecoded = fresh.decode(&round_tripped.record).expect("re-decodes");
    assert!(matches!(
        redecoded.header.message_type(),
        MessageType::Data(DataMessageType::SourceCapabilities)
    ));
}

#[test]
fn merge_lines_up_two_logs_by_host_time() {
    let mut decoder = Decoder::new();
    let report_a = Line::decode(
        record(
            "report",
            Direction::Rx,
            100,
            &control_bytes(ControlMessageType::GoodCRC, 0),
        ),
        &mut decoder,
    );
    let portwright_a = Line::decode(
        record(
            "portwright",
            Direction::Tx,
            50,
            &control_bytes(ControlMessageType::GoodCRC, 0),
        ),
        &mut decoder,
    );
    let report_b = Line::decode(
        record(
            "report",
            Direction::Rx,
            200,
            &control_bytes(ControlMessageType::Accept, 1),
        ),
        &mut decoder,
    );
    let portwright_b = Line::decode(
        record(
            "portwright",
            Direction::Tx,
            150,
            &control_bytes(ControlMessageType::Accept, 1),
        ),
        &mut decoder,
    );

    let merged = pd_log::merge_logs([vec![report_a, report_b], vec![portwright_a, portwright_b]]);
    let times: Vec<u64> = merged.iter().map(|l| l.record.host_time_us).collect();
    assert_eq!(times, [50, 100, 150, 200]);
    let sources: Vec<&str> = merged.iter().map(|l| l.record.source.as_str()).collect();
    assert_eq!(sources, ["portwright", "report", "portwright", "report"]);
}

/// Logs written before the product rename say `"donguru"`: they read back and merge beside `"portwright"` lines.
#[test]
fn old_donguru_label_reads_back() {
    let mut decoder = Decoder::new();
    let mut file = Vec::new();
    for (source, host_time_us) in [("donguru", 50), ("portwright", 100)] {
        let line = Line::decode(
            record(
                source,
                Direction::Tx,
                host_time_us,
                &control_bytes(ControlMessageType::GoodCRC, 0),
            ),
            &mut decoder,
        );
        pd_log::write_line(&mut file, &line).unwrap();
    }
    let lines: Vec<Line> = pd_log::read_lines(&file[..]).collect::<Result<_, _>>().unwrap();
    let merged = pd_log::merge_logs([lines]);
    let sources: Vec<&str> = merged.iter().map(|l| l.record.source.as_str()).collect();
    assert_eq!(sources, ["donguru", "portwright"]);
}
