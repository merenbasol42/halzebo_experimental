"""Arduino IDE'nin sessizce yaptığı iş: bildirimler, birleştirme, satır numaraları."""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).parents[1] / 'cmake'))

from ino_to_cpp import convert, functions  # noqa: E402


def prototypes(source):
    return [text for _, text in functions(source)]


def test_finds_top_level_functions():
    assert prototypes(
        'void setup() {}\n'
        'static const char* name(int a,\n   float b[3]) { if (a) { return 0; } }\n'
        'unsigned long\nnow(void) { return 1; }\n'
        'void IRAM_ATTR onEdge() {}\n'
        'std::vector<int> all() { return {}; }\n'
        'void each(void (*f)(int)) {}\n') == [
            'void setup();',
            'static const char* name(int a, float b[3]);',
            'unsigned long now(void);',
            'void IRAM_ATTR onEdge();',
            'std::vector<int> all();',
            'void each(void (*f)(int));']


def test_ignores_what_is_not_a_function():
    assert prototypes(
        '// void a() {\n/* void b() { */\n#define C void c() {\n'
        'const char* text = "void d() {"; char brace = \'{\';\n'
        'struct S { void e() {} S() {} };\n'
        'enum Mode { ON, OFF };\n'
        'int numbers[] = {1, 2};\n'
        'void S::f() {}\n'
        'template <class T> T g(T t) { return t; }\n'
        'int h(int x = 3) { return x; }\n'
        'auto i = [](int x) { return x; };\n') == []


def test_prototypes_follow_the_types_and_keep_the_line_numbers():
    main = '#include <Servo.h>\nstruct Pose { int x; };\n\nvoid setup() { go({1}); }\n'
    tab = 'void go(Pose p) {}\n'
    assert convert([('m.ino', main), ('t.ino', tab)]) == (
        '#include <Arduino.h>\n'
        '#line 1 "m.ino"\n#include <Servo.h>\nstruct Pose { int x; };\n\n\n'
        'void setup();\nvoid go(Pose p);\n'
        '#line 4 "m.ino"\nvoid setup() { go({1}); }\n\n'
        '#line 1 "t.ino"\nvoid go(Pose p) {}\n\n')
