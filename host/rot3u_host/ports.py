"""Find the Arduino's COM port."""


def list_ports():
    """[(device, description)], Arduino-looking ports first."""
    from serial.tools import list_ports as lp
    ports = [(p.device, p.description or "") for p in lp.comports()]
    key = lambda d: (0 if any(k in d[1] for k in ("Arduino", "CH340", "USB Serial", "Mega")) else 1, d[0])
    return sorted(ports, key=key)
