"""Sketch'in .ino dosyalarını tek bir C++ dosyası yapar.

Arduino IDE'nin yaptığını yapar: başa Arduino.h'yi ekler, dosyaları birleştirir ve işlevlerin
bildirimlerini ilk işlevden önce yazar; bu yüzden işlev, tanımından önce çağrılabilir. Hata
iletileri ve gdb asıl .ino satırlarını gösterir.

Kullanım: ino_to_cpp.py <çıktı.cpp> <ana.ino> [<diğer.ino>...]
"""

from pathlib import Path
import re
import sys

# Yorumlar, metinler ve önişlemci satırları işlev aramasını şaşırtmasın
SKIPPED = re.compile(
    r'//[^\n]*|/\*.*?\*/|"(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\\n])*\''
    r'|^[ \t]*#(?:\\\n|[^\n])*', re.DOTALL | re.MULTILINE)
FUNCTION = re.compile(
    r'(?P<type>[A-Za-z_][\w:<>,*&\s]*?[\s*&])(?P<name>[A-Za-z_]\w*)\s*\((?P<parameters>[^{}]*)\)\s*')
NOT_A_TYPE = re.compile(r'\b(struct|class|enum|union|namespace|extern|template|operator)\b')


def blank(match):
    return re.sub(r'[^\n]', ' ', match.group())


def functions(source):
    """En dıştaki işlev tanımlarının (başladığı yer, bildirimi) listesi."""
    code = SKIPPED.sub(blank, source)
    found, depth, start = [], 0, 0
    for i, char in enumerate(code):
        if char == '{':
            if depth == 0:
                header = code[start:i]
                match = FUNCTION.fullmatch(header.lstrip())
                # Varsayılan değer iki kez yazılamaz; öyle bir işlev tanımından sonra çağrılmalı
                if match and '=' not in header and not NOT_A_TYPE.search(match['type']):
                    begin = i - len(header.lstrip())
                    found.append((begin, ' '.join(header.split()) + ';'))
            depth += 1
        elif char == '}':
            depth -= 1
        if depth == 0 and char in ';}':
            start = i + 1
    return found


def convert(files):
    """`files`: (ad, içerik) listesi, ana dosya başta."""
    prototypes = [text for _, source in files for _, text in functions(source)]
    parts = ['#include <Arduino.h>\n']
    for name, source in files:
        found = functions(source)
        if prototypes and found:
            begin = found[0][0]
            line = source.count('\n', 0, begin) + 1
            parts.append(f'#line 1 "{name}"\n{source[:begin]}\n')
            parts.append('\n'.join(prototypes) + '\n')
            parts.append(f'#line {line} "{name}"\n{source[begin:]}\n')
            prototypes = []
        else:
            parts.append(f'#line 1 "{name}"\n{source}\n')
    return ''.join(parts)


if __name__ == '__main__':
    output, *inputs = sys.argv[1:]
    Path(output).write_text(
        convert([(path, Path(path).read_text(encoding='utf-8')) for path in inputs]),
        encoding='utf-8')
