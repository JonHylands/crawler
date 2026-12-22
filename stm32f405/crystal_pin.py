#
#   Output pins C14 and C15, which this board's MicroPython doesn't offer as Pin('C14')
#
#   They're the STM32's 32 kHz crystal pins, and the build turns the crystal on for its real-time
#   clock, which Crawler doesn't use (time.ticks_ms and sleep_ms don't need it). So: turn the
#   crystal off, and drive the pins through the GPIOC registers. Crawler's board wires them to the
#   back center and back right range sensors' XSHUT. They're weak (3 mA) and slow: enough for that.
#

from machine import Pin

RCC_APB1ENR = 0x40023840
RCC_BDCR = 0x40023870
PWR_CR = 0x40007000
GPIOC_MODER = 0x40020800
GPIOC_BSRR = 0x40020818


class CrystalPin:

    def __init__(self, number):
        from machine import mem32
        self.mem32 = mem32
        self.number = number
        mem32[RCC_APB1ENR] |= 1 << 28       # power interface clock on
        mem32[PWR_CR] |= 1 << 8             # allow writes to the backup domain
        mem32[RCC_BDCR] &= ~1               # crystal off: the pins are ordinary ones again
        self.value(0)
        mem32[GPIOC_MODER] = mem32[GPIOC_MODER] & ~(3 << 2 * number) | 1 << 2 * number

    def value(self, level):
        self.mem32[GPIOC_BSRR] = 1 << (self.number if level else self.number + 16)


def output_pin(name):
    """An output pin by name, C14 and C15 included."""
    if name in ('C14', 'C15'):
        return CrystalPin(int(name[1:]))
    return Pin(name, Pin.OUT)
