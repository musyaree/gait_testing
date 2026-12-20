#!/usr/bin/env python3

# Copyright (c) 2026 Ichiro ITS
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

"""Compare two recordings tick by tick and report the first difference."""

import re
import sys


def parse(path):
    rows = []
    with open(path) as file:
        for line in file:
            parts = line.split()
            numbers = [float(x) for x in re.findall(r'-?\d+\.\d+', ' '.join(parts[5:8]))]
            servos = {key: float(value) for key, value in (p.split(':') for p in parts[8:])}
            rows.append((parts[:5], numbers, servos))
    return rows


def main():
    if len(sys.argv) != 3:
        print('usage: compare.py <before> <after>')
        return 2

    before, after = parse(sys.argv[1]), parse(sys.argv[2])
    if len(before) != len(after):
        print(f'different length: {len(before)} and {len(after)} ticks')
        return 1

    largest_status = largest_servo = 0.0
    for tick, (first, second) in enumerate(zip(before, after)):
        if first[0] != second[0] or first[2].keys() != second[2].keys():
            print(f'tick {tick} differs: {" ".join(first[0])} | {" ".join(second[0])}')
            return 1
        status = [abs(x - y) for x, y in zip(first[1], second[1])]
        servo = [abs(first[2][key] - second[2][key]) for key in first[2]]
        largest_status = max([largest_status] + status)
        largest_servo = max([largest_servo] + servo)

    print(
        f'{len(before)} ticks, same states and joints, largest difference: '
        f'status {largest_status:.2e}, servo {largest_servo:.2e} degree')
    return 0 if largest_status == 0.0 and largest_servo == 0.0 else 1


if __name__ == '__main__':
    sys.exit(main())
