import struct

# helpers to pack floats into bytes:
def pack_to_bytes(value: float) -> list[int]:
    return list(struct.pack('<f', value))

def unpack_to_float(packet: bytearray):
    return struct.unpack('>f', packet)[0]