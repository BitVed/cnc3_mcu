"""Lowercase standalone BOOL, TRUE and FALSE everywhere in C/C++ sources under the working directory. Python 3.8+."""
import argparse
import os
from pathlib import Path
import re
import shutil
import tempfile

EXT = {'.c', '.h', '.cpp', '.hpp', '.cc', '.hh', '.cxx', '.hxx', '.inc', '.inl'}
TOKEN = re.compile(r'\b(?:BOOL|TRUE|FALSE)\b')


def convert(data):
    # Keep every byte outside matches intact, including BOM and CRLF.
    text = data.decode('utf-8', errors='surrogateescape')
    result, count = TOKEN.subn(lambda m: m[0].lower(), text)
    return result.encode('utf-8', errors='surrogateescape'), count


def save(path, data):
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as tmp:
        name = Path(tmp.name)
        tmp.write(data)
    try:
        shutil.copymode(path, name)
        os.replace(name, path)
    finally:
        name.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--apply', action='store_true', help='Write changes')
    parser.add_argument('-r', '--recursive', action='store_true', help='Include subfolders')
    args = parser.parse_args()
    files = total = 0
    for root, dirs, names in os.walk('.'):
        dirs[:] = sorted(d for d in dirs if args.recursive and d != '.git')
        for name in sorted(names):
            path = Path(root) / name
            if path.suffix.lower() not in EXT or path.is_symlink() or not path.is_file():
                continue
            data = path.read_bytes()
            if b'\0' in data:
                print('Skipped binary or UTF-16:', path)
                continue
            result, count = convert(data)
            if count:
                print(path, count)
                if args.apply:
                    save(path, result)
                files += 1
                total += count
    print('Applied' if args.apply else 'Preview', 'files:', files, 'replacements:', total)


if __name__ == '__main__':
    main()
