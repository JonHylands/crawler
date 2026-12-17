#
#   ByteQueue: a fixed-size ring of bytes, with no allocation after it's made.
#
#   For the URC mailbox: lines from the URC wait here for the Pi to read them.
#

class ByteQueue:

    def __init__(self, size):
        self.buffer = bytearray(size)
        self.size = size
        self.head = 0      # next byte to take
        self.count = 0
        self.dropped = 0   # bytes refused because they didn't fit

    def free(self):
        return self.size - self.count

    def put(self, data, length=None):
        """Append all of data, or none of it (so a line is never cut). Returns True if it fit."""
        if length is None:
            length = len(data)
        if length > self.size - self.count:
            self.dropped += length
            return False
        tail = (self.head + self.count) % self.size
        for index in range(length):
            self.buffer[tail] = data[index]
            tail += 1
            if tail == self.size:
                tail = 0
        self.count += length
        return True

    def take_into(self, out, offset, length):
        """Move up to length bytes into out[offset:]. Returns how many were moved."""
        if length > self.count:
            length = self.count
        head = self.head
        for index in range(length):
            out[offset + index] = self.buffer[head]
            head += 1
            if head == self.size:
                head = 0
        self.head = head
        self.count -= length
        return length

    def clear(self):
        self.head = 0
        self.count = 0
