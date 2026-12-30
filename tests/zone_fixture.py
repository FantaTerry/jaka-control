"""Synthetic B3 publisher evidence for temporary FIFOs, never a device source."""


def verified(frame):
    stamp = frame["sample_ms"]
    fields = dict(seq=stamp+1, backend="orbbec", serial="fixture", source_id="a"*64,
                  calibration_sha256="b"*64, received_ms=stamp, frame_no=[stamp, stamp],
                  device_us=[stamp*1000, stamp*1000], max_pair_skew_us=0,
                  height_m=2.2, near_m=.5, body_parts="upper", aligned=True,
                  valid_fraction=.98, quality_ok=frame.get("state") != 2)
    return dict(fields, **frame)
