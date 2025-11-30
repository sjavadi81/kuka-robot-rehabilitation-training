import threading
import time
import socket
import struct

class UdpDoubleReceiver:
    def __init__(self, host="0.0.0.0", port=30001, buffer_size=4096):
        self.host = host
        self.port = port
        self.buffer_size = buffer_size
        self.latest = None

    def start(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind((self.host, self.port))
        print(f"Listening on {self.host}:{self.port}")

        while True:
            data, addr = sock.recvfrom(self.buffer_size)
            doubles = self._parse_doubles(data)
            self.latest = doubles
            print("Latest (inside receiver):", self.latest)

    def get(self):
        return self.latest

    @staticmethod
    def _parse_doubles(data: bytes) -> list[float]:
        if len(data) % 8 != 0:
            data = data[: len(data) // 8 * 8]

        count = len(data) // 8
        if count == 0:
            return []

        return list(struct.unpack(">" + "d" * count, data))


def main_UDP() -> None:
    receiver = UdpDoubleReceiver(port=30001)

    t = threading.Thread(target=receiver.start, daemon=True)
    t.start()

    while True:
        data = receiver.get()
        if data is not None:
            print("In main_UDP, got:", data)
        time.sleep(0.05) 


if __name__ == "__main__":
    main_UDP()
