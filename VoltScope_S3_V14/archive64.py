#!/usr/bin/env python3
"""PQ64CSV1: desktop-only conversion of existing CSV files (no device I/O)."""
import argparse
import csv
import json
import re
import struct
import zlib
from pathlib import Path

MAGIC = b'PQ64CSV1'
END = b'PQ64END1'
U64 = (1 << 64) - 1
STEP = 100
HEADER = struct.Struct('<8sQQ')  # magic, origin_us, step_us
ROW = struct.Struct('<Qhh')      # global index, two signed decivolts
FOOTER = struct.Struct('<8sQI')  # magic, count, CRC32
COLUMNS = ['time_us', 'ch1_V', 'ch2_V']


def uint64(s):
    if not re.fullmatch(r'[0-9]{1,20}', s) or int(s) > U64:
        raise ValueError('expected unsigned 64-bit decimal integer')
    return int(s)


def decivolt(s):
    # Reject extra precision instead of silently rounding existing records.
    if not re.fullmatch(r'[+-]?[0-9]{1,4}(?:\.[0-9]{1,32})?', s):
        raise ValueError('invalid voltage text')
    whole, _, frac = s.lstrip("+-").partition(".")
    x = (int(whole)*10 + int((frac+"0")[0])) * (-1 if s.startswith("-") else 1)
    if any(c != "0" for c in frac[1:]) or not -32768 <= x <= 32767:
        raise ValueError('voltage must fit signed int16 at exact 0.1 V precision')
    return int(x)


def fmt(v):
    return ('-' if v < 0 else '') + str(abs(v) // 10) + '.' + str(abs(v) % 10)


def checked_index(t, origin, previous):
    if t < origin or (t - origin) % STEP:
        raise ValueError('timestamp is before origin or off the 100 us grid')
    i = (t - origin) // STEP
    if previous is not None and i <= previous:
        raise ValueError('duplicate or decreasing timestamp')
    return i


def make_output(dst, operation):
    # Existing paths are never overwritten. Remove incomplete output on handled errors.
    dst = Path(dst)
    with dst.open('xb') as f:
        try:
            result = operation(f)
            f.flush()
        except BaseException:
            f.close()
            dst.unlink(missing_ok=True)
            raise
    return result


def pack(src, dst, origin=None):
    if origin is not None and not 0 <= origin <= U64:
        raise ValueError('invalid origin')
    with Path(src).open('r', encoding='utf-8-sig', newline='') as f:
        reader = csv.reader(f, strict=True)
        if next(reader, None) != COLUMNS:
            raise ValueError('expected CSV header: ' + ','.join(COLUMNS))

        def write(out):
            base = origin
            prev = None
            count = 0
            crc = 0
            for row in reader:
                if len(row) != 3:
                    raise ValueError(f'line {reader.line_num}: expected three fields')
                try:
                    t, a, b = uint64(row[0]), decivolt(row[1]), decivolt(row[2])
                    if base is None:
                        base = t
                    i = checked_index(t, base, prev)
                except ValueError as exc:
                    raise ValueError(f'line {reader.line_num}: {exc}') from exc
                if count == 0:
                    h = HEADER.pack(MAGIC, base, STEP)
                    out.write(h)
                    crc = zlib.crc32(h)
                raw = ROW.pack(i, a, b)
                out.write(raw)
                crc = zlib.crc32(raw, crc)
                prev = i
                count += 1
            if not count:
                raise ValueError('empty CSV')
            tail = struct.pack('<8sQ', END, count)
            out.write(tail + struct.pack('<I', zlib.crc32(tail, crc)))
            return count

        return make_output(dst, write)


def inspect_stream(f, out=None):
    f.seek(0, 2)
    size = f.tell()
    payload = size - HEADER.size - FOOTER.size
    if payload < ROW.size or payload % ROW.size:
        raise ValueError('invalid size / incomplete file')
    count = payload // ROW.size
    f.seek(0)
    h = f.read(HEADER.size)
    magic, origin, step = HEADER.unpack(h)
    if magic != MAGIC or step != STEP:
        raise ValueError('unsupported header')
    crc = zlib.crc32(h)
    first = prev = None
    missing = 0
    for _ in range(count):
        raw = f.read(ROW.size)
        if len(raw) != ROW.size:
            raise ValueError('truncated row')
        crc = zlib.crc32(raw, crc)
        i, a, b = ROW.unpack(raw)
        if i > (U64 - origin) // STEP or (prev is not None and i <= prev):
            raise ValueError('invalid index or timestamp overflow')
        if first is None:
            first = i
        else:
            missing += i - prev - 1
        prev = i
        if out is not None:
            out.write(f'{origin+i*STEP},{fmt(a)},{fmt(b)}\n'.encode('ascii'))
    tail = f.read(FOOTER.size)
    if len(tail) != FOOTER.size or f.read(1):
        raise ValueError('invalid footer size')
    end, declared, expected = FOOTER.unpack(tail)
    if end != END or declared != count or zlib.crc32(tail[:-4], crc) != expected:
        raise ValueError('invalid footer or CRC32 mismatch')
    # Strings preserve exact integers in JavaScript and other JSON consumers.
    return {'format': MAGIC.decode(), 'integrity': 'CRC_OK',
            'origin_us': str(origin), 'step_us': STEP, 'count': str(count),
            'first_index': str(first), 'last_index': str(prev),
            'first_time_us': str(origin + first * STEP),
            'last_time_us': str(origin + prev * STEP),
            'missing_between_rows': str(missing), 'stored_bytes': str(size),
            'crc32': f'{expected:08x}'}


def verify(src):
    with Path(src).open('rb') as f:
        return inspect_stream(f)


def unpack(src, dst):
    with Path(src).open('rb') as f:
        before = inspect_stream(f)  # Do not export unverified input.

        def write(out):
            out.write((','.join(COLUMNS) + '\n').encode('ascii'))
            after = inspect_stream(f, out)
            if before != after:
                raise ValueError('input changed during export')
            return after

        return make_output(dst, write)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest='command', required=True)
    a = sub.add_parser('pack'); a.add_argument('csv', type=Path); a.add_argument('output', type=Path)
    a.add_argument('--origin-us', type=uint64, default=None)
    a = sub.add_parser('verify'); a.add_argument('file', type=Path)
    a = sub.add_parser('unpack'); a.add_argument('file', type=Path); a.add_argument('output', type=Path)
    args = p.parse_args()
    try:
        if args.command == 'pack':
            pack(args.csv, args.output, args.origin_us)
            result = verify(args.output)
        elif args.command == 'verify':
            result = verify(args.file)
        else:
            result = unpack(args.file, args.output)
        print(json.dumps(result, indent=2))
    except (OSError, ValueError, csv.Error, struct.error) as exc:
        p.exit(1, f'ERROR: {exc}\n')


if __name__ == '__main__':
    main()
