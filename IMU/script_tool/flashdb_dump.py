#!/usr/bin/env python3
"""
FlashDB KVDB Dump Tool — pyOCD-based flash reader + FlashDB binary parser.

Usage:
  # Single read + parse
  python flashdb_dump.py -a 0x0801E000 -l 0x2000 -o report.md

  # Continuous reset + dump (GC capture)
  python flashdb_dump.py -a 0x0801E000 -l 0x2000 -n 30 -o ./gc_dumps/

  # Raw hex dump, no FlashDB parsing
  python flashdb_dump.py -a 0x08000000 -l 0x100 --raw
"""

import argparse
import binascii
import os
import struct
import sys
import time

# ──────────────────────────────────────────────
# FlashDB binary constants (FDB_WRITE_GRAN=32)
# ──────────────────────────────────────────────

FDB0_MAGIC = 0x30424446  # "FDB0" little-endian
KV00_MAGIC = 0x3030564B  # "KV00" little-endian
SECTOR_SIZE = 0x800       # 2 KB
WRITE_GRAN_BYTES = 4      # 32 bits / 8

# Status table sizes for FDB_WRITE_GRAN=32
# formula: ((n-1) * 32 + 7) // 8
STORE_STATUS_SIZE = ((4 - 1) * 32 + 7) // 8   # 12
DIRTY_STATUS_SIZE = ((4 - 1) * 32 + 7) // 8    # 12
KV_STATUS_SIZE    = ((6 - 1) * 32 + 7) // 8    # 20

SECTOR_HDR_SIZE = 36  # 12+12+4+4+4, aligned to 4

KV_HDR_SIZE = 40  # 20+4+4+4+1+3(pad)+4, aligned to 4

STORE_NAMES = ['UNUSED', 'EMPTY', 'USING', 'FULL']
DIRTY_NAMES = ['UNUSED', 'FALSE',  'TRUE', 'GC']
KV_STATUS_NAMES = ['UNUSED', 'PRE_WRITE', 'WRITE', 'PRE_DELETE', 'DELETED', 'ERR_HDR']


# ──────────────────────────────────────────────
# Status table decoder (FDB_WRITE_GRAN=32)
# ──────────────────────────────────────────────

def decode_status(table: bytes, num_states: int) -> int:
    """
    Decode status table for FDB_WRITE_GRAN=32.
    Each level k (1-indexed) writes byte[(k-1)*4] = 0x00.
    Returns the highest set status index (0 = UNUSED).
    """
    for k in range(num_states - 1, 0, -1):
        idx = (k - 1) * 4
        if idx < len(table) and table[idx] == 0x00:
            return k
    return 0


# ──────────────────────────────────────────────
# CRC32 (matches FlashDB: init=0xFFFFFFFF, final_xor=0xFFFFFFFF)
# ──────────────────────────────────────────────

def flashdb_crc32(data: bytes) -> int:
    # FlashDB _fdb_calc_crc32(0, data):
    #   crc = 0 ^ 0xFFFFFFFF = 0xFFFFFFFF  (initial XOR)
    #   process bytes
    #   return crc ^ 0xFFFFFFFF              (final XOR)
    # binascii.crc32(data) does:
    #   internal = 0; zlib: v = 0 ^ 0xFFFFFFFF = 0xFFFFFFFF; process; return v ^ 0xFFFFFFFF
    # These are EQUIVALENT. DO NOT pass 0xFFFFFFFF as initial value —
    #   that would cancel the initial XOR (0xFFFFFFFF ^ 0xFFFFFFFF = 0).
    return binascii.crc32(data) & 0xFFFFFFFF


# ──────────────────────────────────────────────
# FlashDB parser
# ──────────────────────────────────────────────

class KVInfo:
    __slots__ = ('offset', 'status', 'status_name', 'magic_ok', 'total_len',
                 'crc_stored', 'crc_calc', 'crc_ok',
                 'name', 'name_len', 'value_len', 'value_raw', 'value_str')

    def __init__(self):
        self.offset = 0
        self.status = 0
        self.status_name = ''
        self.magic_ok = False
        self.total_len = 0
        self.crc_stored = 0
        self.crc_calc = 0
        self.crc_ok = False
        self.name = ''
        self.name_len = 0
        self.value_len = 0
        self.value_raw = b''
        self.value_str = ''


class SectorInfo:
    __slots__ = ('index', 'store_status', 'store_name', 'dirty_status', 'dirty_name',
                 'magic_ok', 'combined', 'erased', 'kvs')

    def __init__(self):
        self.index = 0
        self.store_status = 0
        self.store_name = ''
        self.dirty_status = 0
        self.dirty_name = ''
        self.magic_ok = False
        self.combined = 0
        self.erased = False
        self.kvs = []


def parse_sector(data: bytes, sector_idx: int) -> SectorInfo:
    info = SectorInfo()
    info.index = sector_idx
    info.erased = all(b == 0xFF for b in data)

    if len(data) < SECTOR_HDR_SIZE:
        return info

    store_tbl = data[0:12]
    dirty_tbl = data[12:24]
    magic = struct.unpack_from('<I', data, 24)[0]
    combined = struct.unpack_from('<I', data, 28)[0]

    info.store_status = decode_status(store_tbl, 4)
    info.store_name = STORE_NAMES[info.store_status]
    info.dirty_status = decode_status(dirty_tbl, 4)
    info.dirty_name = DIRTY_NAMES[info.dirty_status]
    info.magic_ok = (magic == FDB0_MAGIC)
    info.combined = combined

    if not info.magic_ok:
        return info

    # Parse KV entries
    offset = SECTOR_HDR_SIZE  # 36
    while offset + KV_HDR_SIZE <= len(data):
        kv_status_tbl = data[offset:offset + KV_STATUS_SIZE]
        kv_magic = struct.unpack_from('<I', data, offset + 20)[0]
        kv_status = decode_status(kv_status_tbl, 6)

        if kv_magic != KV00_MAGIC or kv_status == 0:
            break

        kv = KVInfo()
        kv.offset = offset
        kv.status = kv_status
        kv.status_name = KV_STATUS_NAMES[kv_status]
        kv.magic_ok = (kv_magic == KV00_MAGIC)
        kv.total_len = struct.unpack_from('<I', data, offset + 24)[0]
        kv.crc_stored = struct.unpack_from('<I', data, offset + 28)[0]
        kv.name_len = data[offset + 32]
        kv.value_len = struct.unpack_from('<I', data, offset + 36)[0]

        name_start = offset + KV_HDR_SIZE  # 40
        if kv.name_len == 0 or kv.name_len > 64 or name_start + kv.name_len > len(data):
            break

        kv.name = data[name_start:name_start + kv.name_len].decode('ascii', errors='replace')

        value_start = name_start + ((kv.name_len + 3) & ~3)
        if value_start + kv.value_len > len(data):
            break

        kv.value_raw = data[value_start:value_start + kv.value_len]
        kv.value_str = format_value(kv.value_raw)

                # CRC matches FlashDB fdb_kvdb.c write path (lines 1216-1229):
        #   crc32 = fdb_calc_crc32(0, &name_len, sizeof(uint32_t))
        #   crc32 = fdb_calc_crc32(,  &value_len, sizeof(uint32_t))
        #   crc32 = fdb_calc_crc32(,  key,        name_len)
        #   align_remain = FDB_WG_ALIGN(name_len) - name_len  → N bytes 0xFF
        #   for each: fdb_calc_crc32(, &ff, 1)
        #   crc32 = fdb_calc_crc32(,  value,      value_len)
        #   align_remain = FDB_WG_ALIGN(value_len) - value_len  → N bytes 0xFF
        #   for each: fdb_calc_crc32(, &ff, 1)
        # FDB_WG_ALIGN(n) = ((n) + 3) & ~3  (for FDB_WRITE_GRAN=32)
        def wg_align(n): return ((n) + 3) & ~3
        name_pad_cnt = wg_align(kv.name_len) - kv.name_len
        val_pad_cnt = wg_align(kv.value_len) - kv.value_len
        crc_name_pad = data[offset + 32 : offset + 36]   # name_len(1B) + 0xFF×3
        crc_value_le = data[offset + 36 : offset + 40]   # value_len as uint32 LE
        crc_body = data[name_start : name_start + kv.name_len]
        crc_body += b'\xff' * name_pad_cnt
        crc_body += kv.value_raw
        crc_body += b'\xff' * val_pad_cnt
        crc_input = crc_name_pad + crc_value_le + crc_body
        kv.crc_calc = flashdb_crc32(crc_input) & 0xFFFFFFFF
        kv.crc_ok = (kv.crc_stored == kv.crc_calc)

        info.kvs.append(kv)

        # Advance to next KV (4-byte aligned)
        entry_end = name_start + kv.name_len + kv.value_len
        offset = (entry_end + 3) & ~3

    return info


def format_value(raw: bytes) -> str:
    """Pretty-print a KV value."""
    length = len(raw)
    if length == 0:
        return '(empty)'
    if length <= 4:
        val = int.from_bytes(raw, 'little')
        return f'{val}'
    # Try ASCII string (null-terminated)
    if raw[-1] == 0x00:
        try:
            return '"' + raw[:-1].decode('ascii') + '"'
        except (UnicodeDecodeError, ValueError):
            pass
    # Try hex
    return '0x' + raw.hex()


def parse_all(data: bytes, num_sectors: int = 4) -> list:
    return [parse_sector(data[i * SECTOR_SIZE:(i + 1) * SECTOR_SIZE], i)
            for i in range(num_sectors)]


# ──────────────────────────────────────────────
# Markdown report generator
# ──────────────────────────────────────────────

def gen_report(sectors: list, address: int, reset_num: int = 0,
               title: str = None, raw_data: bytes = None) -> str:
    lines = []
    if title:
        lines.append(f'# {title}')
    else:
        lines.append(f'# FlashDB KVDB Dump — Reset #{reset_num}')

    lines.append('')
    lines.append(f'- **Target:** gd32f303cb')
    lines.append(f'- **Address:** 0x{address:08X}')
    lines.append(f'- **Size:** {len(sectors) * SECTOR_SIZE} bytes '
                 f'({len(sectors)} sectors × {SECTOR_SIZE // 1024}KB)')
    lines.append('')

    # Find boot_count
    boot_val = None
    for s in reversed(sectors):
        for kv in reversed(s.kvs):
            if kv.name == 'boot_count' and kv.status == 2:
                try:
                    boot_val = int(kv.value_str)
                except ValueError:
                    pass
                break
        if boot_val is not None:
            break

    if boot_val is not None:
        lines.append(f'**Latest boot_count:** {boot_val}')
        lines.append('')

    # Sector overview table
    lines.append('## Sector Overview')
    lines.append('')
    lines.append('| Sector | Store | Dirty | Magic | #Live | #Deleted | #Total |')
    lines.append('|--------|-------|-------|-------|-------|----------|--------|')
    for s in sectors:
        if s.erased:
            lines.append(f'| {s.index} | ERASED | - | - | - | - | - |')
        elif not s.magic_ok:
            lines.append(f'| {s.index} | BAD | - | ✗ | - | - | - |')
        else:
            live_cnt = sum(1 for kv in s.kvs if kv.status == 2)
            del_cnt = sum(1 for kv in s.kvs if kv.status >= 4)
            total = len(s.kvs)
            lines.append(f'| {s.index} | {s.store_name} | {s.dirty_name} '
                         f'| ✓ | {live_cnt} | {del_cnt} | {total} |')
    lines.append('')

    # Per-sector detail
    for s in sectors:
        if s.erased or not s.magic_ok:
            continue
        lines.append(f'## Sector {s.index} Detail')
        lines.append('')
        lines.append(f'- **Store:** {s.store_name} (status={s.store_status})')
        lines.append(f'- **Dirty:** {s.dirty_name} (status={s.dirty_status})')
        lines.append(f'- **Combined:** 0x{s.combined:08X}')
        lines.append('')

        if not s.kvs:
            lines.append('*(no KV entries)*')
            lines.append('')
            continue

        lines.append('| # | Offset | Name | Status | CRC | Value | Value Raw |')
        lines.append('|---|--------|------|--------|-----|-------|-----------|')
        for i, kv in enumerate(s.kvs):
            offset_str = f'+0x{kv.offset:04X}'
            status_str = f'{kv.status_name}({kv.status})'
            crc_str = '✓' if kv.crc_ok else f'✗({kv.crc_stored:08X}≠{kv.crc_calc:08X})'
            val_raw = kv.value_raw.hex()[:32]
            lines.append(f'| {i} | {offset_str} | {kv.name} | {status_str} '
                         f'| {crc_str} | {kv.value_str} | `{val_raw}` |')
        lines.append('')

        # Hex dump for this sector
        lines.append('### Hex Dump')
        lines.append('')
        lines.append('```')
        if raw_data:
            sec_start = s.index * SECTOR_SIZE
            sec_data = raw_data[sec_start:sec_start + SECTOR_SIZE]
        else:
            sec_data = b''
        lines.append(hex_dump(sec_data, address + sec_start))
        lines.append('```')
        lines.append('')

    return '\n'.join(lines)


def hex_dump(data: bytes, base_addr: int) -> str:
    lines = []
    for i in range(0, len(data), 16):
        chunk = data[i:i + 16]
        hex_part = ' '.join(f'{b:02x}' for b in chunk[:8])
        hex_part2 = ' '.join(f'{b:02x}' for b in chunk[8:])
        ascii_part = ''.join(chr(b) if 0x20 <= b < 0x7f else '.' for b in chunk)
        addr = base_addr + i
        if hex_part2:
            lines.append(f'{addr:08X}  {hex_part:<23} {hex_part2:<23} |{ascii_part}|')
        else:
            lines.append(f'{addr:08X}  {hex_part:<23}  {ascii_part}')
    return '\n'.join(lines)





def gen_evolution_report(dumps: list, address: int) -> str:
    """Generate evolution report from multiple dumps."""
    lines = []
    lines.append('# FlashDB KVDB GC Evolution Report')
    lines.append('')
    lines.append(f'- **Address:** 0x{address:08X}')
    lines.append(f'- **Sectors:** {len(dumps[0][0]) if dumps else 0}')
    lines.append(f'- **Dumps:** {len(dumps)}')
    lines.append('')

    # Summary table
    lines.append('## Evolution Summary')
    lines.append('')
    lines.append('| # | boot | S0 | S1 | S2 | S3 |')
    lines.append('|---|------|----|----|----|----|')

    prev_states = [(-1, -1, False) for _ in range(4)]

    for i, (sectors, reset_num) in enumerate(dumps):
        boot_val = None
        for s in reversed(sectors):
            for kv in reversed(s.kvs):
                if kv.name == 'boot_count' and kv.status == 2:
                    try:
                        boot_val = int(kv.value_str)
                    except ValueError:
                        pass
                    break
            if boot_val is not None:
                break

        sec_strs = []
        for s in sectors:
            if s.erased:
                sec_strs.append('ERASED')
            elif not s.magic_ok:
                sec_strs.append(f'BAD({s.store_name}/{s.dirty_name})')
            else:
                live_names = [kv.name for kv in s.kvs if kv.status == 2]
                live_str = ','.join(live_names) if live_names else '-'
                sec_strs.append(f'{s.store_name}/{s.dirty_name}({live_str})')

        # GC markers
        markers = []
        for si in range(4):
            p = prev_states[si]
            cur = sectors[si]
            ps = p[0]  # prev store
            pd = p[1]  # prev dirty
            pe = p[2]  # prev erased
            if pe and not cur.erased:
                markers.append(f'←{si}写入了')
            elif not pe and cur.erased:
                markers.append(f'→{si}被擦除')

        line = f'| {reset_num} | {boot_val or "-"} | {sec_strs[0]} | {sec_strs[1]} | {sec_strs[2]} | {sec_strs[3]} |'
        if markers:
            line += '  ← GC: ' + ', '.join(markers)
        lines.append(line)

        for si in range(4):
            s = sectors[si]
            prev_states[si] = (s.store_status, s.dirty_status, s.erased)

    lines.append('')

    # GC event details
    lines.append('## GC Events')
    lines.append('')
    gc_count = 0
    prev_states2 = [(-1, -1, False) for _ in range(4)]

    for i, (sectors, reset_num) in enumerate(dumps):
        events = []
        for si in range(4):
            cur = sectors[si]
            p = prev_states2[si]
            pe = p[2]
            if pe and not cur.erased:
                events.append(f'S{si} 从 ERASED 变为 {cur.store_name}/{cur.dirty_name}')
            elif not pe and cur.erased:
                events.append(f'S{si} 被擦除 (之前 {STORE_NAMES[p[0]]}/{DIRTY_NAMES[p[1]]})')
        if events:
            gc_count += 1
            lines.append(f'### GC Event #{gc_count} (Reset #{reset_num})')
            lines.append('')
            for ev in events:
                lines.append(f'- {ev}')
            lines.append('')

        for si in range(4):
            s = sectors[si]
            prev_states2[si] = (s.store_status, s.dirty_status, s.erased)

    if gc_count == 0:
        lines.append('*(no GC events detected)*')
        lines.append('')

    return '\n'.join(lines)


# ──────────────────────────────────────────────
# pyOCD I/O
# ──────────────────────────────────────────────

def connect_target(target_name: str):
    """Connect to target via pyOCD."""
    from pyocd.core.helpers import ConnectHelper
    session = ConnectHelper.session_with_chosen_probe(
        return_first=True, target_override=target_name)
    if session is None:
        raise RuntimeError('No debug probe found')
    session.open()
    return session


def read_flash(session, address: int, length: int) -> bytes:
    """Read flash memory via pyOCD."""
    raw = session.target.read_memory_block8(address, length)
    return bytes(raw)


def reset_target(session):
    """Reset target and let it run."""
    session.target.reset()


def close_session(session):
    """Close pyOCD session."""
    session.close()


# ──────────────────────────────────────────────
# Main
# ──────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(
        description='FlashDB KVDB Dump Tool — read flash + parse FlashDB via pyOCD')

    parser.add_argument('-t', '--target', default='gd32f303cb',
                        help='MCU target (default: gd32f303cb)')
    parser.add_argument('-a', '--address', type=lambda x: int(x, 0),
                        default=0x0801E000,
                        help='Flash address (default: 0x0801E000)')
    parser.add_argument('-l', '--length', type=lambda x: int(x, 0),
                        default=0x2000,
                        help='Read length in bytes (default: 0x2000)')
    parser.add_argument('-n', '--resets', type=int, default=1,
                        help='Number of reset+dump iterations (default: 1)')
    parser.add_argument('-o', '--output',
                        help='Output path: file for single dump, '
                             'directory for multi-dump')
    parser.add_argument('-i', '--interval', type=float, default=2.0,
                        help='Wait seconds after reset (default: 2.0)')
    parser.add_argument('--raw', action='store_true',
                        help='Skip FlashDB parsing, save raw hex dump')

    args = parser.parse_args()

    # Validate address/length alignment
    if args.address % 4 != 0:
        print('Error: address must be 4-byte aligned', file=sys.stderr)
        sys.exit(1)
    if args.length % 4 != 0:
        print('Error: length must be 4-byte aligned', file=sys.stderr)
        sys.exit(1)

    out_path = args.output
    single_file = (args.resets == 1)

    if not out_path:
        if single_file:
            out_path = 'flashdb_report.md'
        else:
            out_path = 'gc_dumps'

    if not single_file:
        os.makedirs(out_path, exist_ok=True)

    # Connect
    print(f'Connecting to {args.target}...')
    session = connect_target(args.target)
    print('Connected.')

    try:
        dumps = []

        for i in range(args.resets):
            if i > 0:
                print(f'  Reset #{i}/{args.resets - 1}...')
                reset_target(session)
                time.sleep(args.interval)

            print(f'  Reading 0x{args.address:X} +0x{args.length:X}...')
            data = read_flash(session, args.address, args.length)

            if single_file:
                # Generate single full report
                sectors = parse_all(data, args.length // SECTOR_SIZE)
                report = gen_report(sectors, args.address, reset_num=i,
                                    raw_data=data)
                with open(out_path, 'w', encoding='utf-8') as f:
                    f.write(report)
                print(f'Report written to {out_path}')
            else:
                # Save raw binary
                bin_path = os.path.join(out_path, f'dump_{i:03d}.bin')
                with open(bin_path, 'wb') as f:
                    f.write(data)

                # Parse and save per-dump report
                sectors = parse_all(data, args.length // SECTOR_SIZE)
                report = gen_report(sectors, args.address, reset_num=i,
                                    title=f'Reset #{i}', raw_data=data)
                report_path = os.path.join(out_path, f'dump_{i:03d}.md')
                with open(report_path, 'w', encoding='utf-8') as f:
                    f.write(report)

                dumps.append((sectors, i))

                print(f'  dump_{i:03d}.bin + dump_{i:03d}.md saved '
                      f'(boot={get_boot_count(sectors)})')

        # Generate evolution report for multi-dump
        if not single_file and dumps:
            evo = gen_evolution_report(dumps, args.address)
            evo_path = os.path.join(out_path, 'EVOLUTION.md')
            with open(evo_path, 'w', encoding='utf-8') as f:
                f.write(evo)
            print(f'Evolution report written to {evo_path}')

        # Raw hex dump mode
        if args.raw:
            hex_text = hex_dump(data, args.address)
            if single_file:
                base, _ = os.path.splitext(out_path)
                hex_path = base + '_hexdump.md'
            else:
                hex_path = os.path.join(out_path, 'hexdump.md')
            with open(hex_path, 'w', encoding='utf-8') as f:
                f.write(hex_text)
            print(f'Hex dump written to {hex_path}')

    finally:
        close_session(session)

    print('Done.')


def get_boot_count(sectors: list) -> int:
    for s in reversed(sectors):
        for kv in reversed(s.kvs):
            if kv.name == 'boot_count' and kv.status == 2:
                try:
                    return int(kv.value_str)
                except (ValueError, TypeError):
                    pass
    return -1


if __name__ == '__main__':
    main()
