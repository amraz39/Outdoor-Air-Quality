"""Display the firmware LED mode as red, orange and green on/off states."""


def led_states(mode, elapsed_ms):
    """Return (red, orange, green), or None when no valid mode is available.

    Animation uses dashboard time: V62 provides the mode, not individual
    LED transitions, so blink phase need not match the physical device.
    """
    if mode is None or mode not in range(13):
        return None
    slow = int(elapsed_ms) % 1000 < 500
    fast = int(elapsed_ms) % 500 < 250
    sensor = int(elapsed_ms) % 2000 < 1000
    return {
        0: (slow, False, False),
        1: (False, fast, False),
        2: (False, sensor, False),
        3: (False, False, True),
        4: (False, True, False),
        5: (True, False, False),
        6: (False, True, True),
        7: (True, True, False),
        8: (slow, True, False),
        9: (True, True, slow),
        10: (True, True, True),  # older startup firmware
        11: (slow, slow, slow),
        12: (False, True, False),
    }[mode]
