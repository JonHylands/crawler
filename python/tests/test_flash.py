"""What crawler.flash sends to the STM32."""
import ast
import hashlib
import os

from crawler import flash


def test_every_module_the_firmware_imports_is_sent():
    seen, todo = set(), ['main']
    while todo:
        name = todo.pop()
        tree = ast.parse(open(os.path.join(flash.FIRMWARE_DIR, name + '.py')).read())
        for node in ast.walk(tree):
            names = [a.name for a in node.names] if isinstance(node, ast.Import) else \
                [node.module] if isinstance(node, ast.ImportFrom) else []
            for n in names:
                if n not in seen and os.path.isfile(os.path.join(flash.FIRMWARE_DIR, n + '.py')):
                    seen.add(n)
                    todo.append(n)
    assert seen == set(flash.MODULES)


def test_plan_sends_changes_and_removes_old_source():
    files = {'util.mpy': b'new', 'imu.mpy': b'same', 'main.py': b'main'}
    on_board = {'util.mpy': 'old', 'imu.mpy': hashlib.sha256(b'same').hexdigest(), 'util.py': 'x', 'boot.py': 'y'}
    assert flash.plan(files, on_board) == (['util.mpy', 'main.py'], ['util.py'])
