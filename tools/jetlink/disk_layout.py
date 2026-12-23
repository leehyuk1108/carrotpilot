"""GPT for the Jetson disk, always in the NVMe's 512-byte sectors.

A USB enclosure may present 4096-byte sectors, but the Jetson reads the same bytes from the bare NVMe. So the table is
written as plain bytes at fixed offsets and never through the kernel's idea of the enclosure's sector size.
"""
import struct
import uuid
import zlib

SECTOR = 512
ENTRIES, ENTRY = 128, 128
ALIGN = 2048
FIRST = 34
TABLE = ENTRIES * ENTRY
HEAD = 1 << 20  # Protective MBR, primary table and the free space before the first partition.
TAIL = 33 * SECTOR
GROW = 'grow'


def guid(value):
  return uuid.UUID(value).bytes_le


def validate(partitions):
  """Exactly one growing partition, physically last, and nothing overlapping before it."""
  numbers = [p['number'] for p in partitions]
  if not partitions or len(set(numbers)) != len(numbers) or not all(type(n) is int and 1 <= n <= ENTRIES for n in numbers):
    raise ValueError('Invalid partition numbers')
  last = FIRST - 1
  growing = [p for p in partitions if p['end'] == GROW]
  if len(growing) != 1:
    raise ValueError('Expected one growing partition')
  for p in sorted(partitions, key=lambda p: p['start']):
    if last is None:
      raise ValueError('The growing partition must be physically last')
    if type(p['start']) is not int or p['start'] <= last or p['start'] < ALIGN:
      raise ValueError('Overlapping or misplaced partition')
    if len(p['name'].encode('utf-16-le')) > 72:
      raise ValueError('Partition name too long')
    if p['end'] == GROW:
      if p['start'] % ALIGN:
        raise ValueError('The growing partition must be aligned')
      last = None
    elif type(p['end']) is int and p['end'] >= p['start']:
      last = p['end']
    else:
      raise ValueError('Invalid partition end')
  return growing[0]


def grown_end(size):
  """The last sector of the growing partition on a disk of this many bytes."""
  return (size // SECTOR - FIRST + 1) // ALIGN * ALIGN - 1


def build(partitions, size, disk_guid, guids):
  """(head, tail) for a disk of size bytes. guids maps each partition number to its own GUID on this disk."""
  growing = validate(partitions)
  sectors = size // SECTOR
  if grown_end(size) <= growing['start']:
    raise ValueError('The disk is too small')
  table = bytearray(TABLE)
  for p in partitions:
    end = grown_end(size) if p['end'] == GROW else p['end']
    struct.pack_into('<16s16sQQQ72s', table, (p['number'] - 1) * ENTRY, guid(p['type']), guid(guids[p['number']]), p['start'], end,
                     p.get('attributes', 0), p['name'].encode('utf-16-le'))

  def header(own, other, table_at):
    data = bytearray(SECTOR)
    struct.pack_into('<8sIIIIQQQQ16sQIII', data, 0, b'EFI PART', 0x10000, 92, 0, 0, own, other, FIRST, sectors - FIRST,
                     guid(disk_guid), table_at, ENTRIES, ENTRY, zlib.crc32(table))
    struct.pack_into('<I', data, 16, zlib.crc32(data[:92]))
    return data

  mbr = bytearray(SECTOR)
  struct.pack_into('<8BII', mbr, 446, 0, 0, 2, 0, 0xee, 0xff, 0xff, 0xff, 1, min(sectors - 1, 0xffffffff))
  mbr[510:] = b'\x55\xaa'
  head = bytes(mbr + header(1, sectors - 1, 2) + table).ljust(HEAD, b'\0')
  return head, bytes(table + header(sectors - 1, 1, sectors - 33))


def parse(head):
  """The partitions of a disk from its first bytes, or None without a valid primary GPT. Never raises on garbage."""
  for sector in (SECTOR, 4096):
    data = head[sector:sector + 92]
    if len(data) < 92 or data[:8] != b'EFI PART':
      continue
    _, _, size, crc, _, _, _, _, _, disk, table_at, count, entry, table_crc = struct.unpack('<8sIIIIQQQQ16sQIII', data)
    if size != 92 or not 1 <= count <= 1024 or entry not in (128, 256, 512):
      return None
    check = bytearray(data)
    check[16:20] = b'\0' * 4
    table = head[table_at * sector:table_at * sector + count * entry]
    if zlib.crc32(check) != crc or len(table) != count * entry or zlib.crc32(table) != table_crc:
      return None
    found = []
    for index in range(count):
      kind, own, start, end, attributes, name = struct.unpack_from('<16s16sQQQ72s', table, index * entry)
      if any(kind):
        found.append({'number': index + 1, 'type': str(uuid.UUID(bytes_le=kind)), 'guid': str(uuid.UUID(bytes_le=own)),
                      'start': start, 'end': end, 'attributes': attributes,
                      'name': name.decode('utf-16-le', 'replace').split('\0')[0]})
    return {'guid': str(uuid.UUID(bytes_le=disk)), 'sector': sector, 'partitions': found}
  return None


def mbr_partitions(head):
  """Occupied entries of an old-style table, for showing what a disk holds."""
  if len(head) < SECTOR or head[510:512] != b'\x55\xaa':
    return []
  rows = [struct.unpack_from('<B3xB3xII', head, 446 + 16 * i) for i in range(4)]
  return [{'number': i + 1, 'type': f'{kind:02x}', 'start': start, 'sectors': count}
          for i, (_, kind, start, count) in enumerate(rows) if kind and kind != 0xee and count]
