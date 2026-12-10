#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Build the pinned STM32 application and bootloader without IDE workspace state."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import struct
import subprocess

ROOT = Path(__file__).resolve().parents[1]
FW = ROOT / 'firmware'
EPOCH = '1789088702'  # Reproduce the archived App's "Sep 11 2026 01:05:02" build string.

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--toolchain-bin', type=Path, help='Directory containing arm-none-eabi-gcc')
    parser.add_argument('--build-dir', type=Path, default=FW / 'build')
    parser.add_argument('--target', choices=('all', 'app', 'bootloader'), default='all')
    parser.add_argument('--jobs', type=int, default=min(8, os.cpu_count() or 1))
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error('--jobs must be positive')
    suffix = '.exe' if os.name == 'nt' else ''
    def tool(name):
        binary = 'arm-none-eabi-' + name + suffix
        found = str(args.toolchain_bin / binary) if args.toolchain_bin else shutil.which(binary)
        if not found or not Path(found).is_file():
            parser.error(f'{binary} not found; set PATH or --toolchain-bin')
        return str(Path(found).resolve())
    gcc, objcopy, size = (tool(name) for name in ('gcc', 'objcopy', 'size'))
    output = args.build_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, SOURCE_DATE_EPOCH=os.environ.get('SOURCE_DATE_EPOCH', EPOCH))
    def run(command):
        result = subprocess.run(command, cwd=FW, env=env, capture_output=True, text=True)
        if result.returncode:
            raise RuntimeError(result.stdout + result.stderr)
        return result.stdout + result.stderr
    version = run([gcc, '--version']).splitlines()[0]
    includes = ['Core/Inc', 'USB_Device/App', 'USB_Device/Target',
                'Drivers/STM32G4xx_HAL_Driver/Inc', 'Drivers/STM32G4xx_HAL_Driver/Inc/Legacy',
                'Drivers/CMSIS/Include', 'Drivers/CMSIS/Device/ST/STM32G4xx/Include',
                'Middlewares/ST/STM32_USB_Device_Library/Core/Inc',
                'Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc']
    app_sources = json.loads((ROOT / 'scripts/firmware_sources.json').read_text())
    makefile = (FW / 'Bootloader/Makefile').read_text()
    section = makefile.split('SOURCES :=', 1)[1].split('OBJECT_NAMES', 1)[0]
    boot_sources = [s.replace('$(ROOT)/', '') if s.startswith('$(ROOT)/') else 'Bootloader/' + s
                    for s in re.findall(r'(?:Src/|\$\(ROOT\)/)[^\s\\]+', section)]
    targets = ('app', 'bootloader') if args.target == 'all' else (args.target,)
    for target in targets:
        boot = target == 'bootloader'
        sources = boot_sources if boot else app_sources
        target_dir = output / target
        target_dir.mkdir(parents=True, exist_ok=True)
        cpu = ['-mcpu=cortex-m4', '-mthumb']
        if not boot:
            cpu += ['-mfpu=fpv4-sp-d16', '-mfloat-abi=hard']
        flags = cpu + ['-g3', '-Og' if boot else '-O0', '-ffunction-sections', '-fdata-sections',
                       '-Wall', '-DUSE_HAL_DRIVER', '-DSTM32G474xx',
                       f'-ffile-prefix-map={ROOT.as_posix()}=/omnihand-open',
                       f'-ffile-prefix-map={str(ROOT)}=/omnihand-open']
        include_dirs = list(includes)
        if boot:
            flags += ['-Wextra', '-Wno-unused-parameter', '-DOMNIHAND_BOOTLOADER', '-DHSE_VALUE=8000000']
            include_dirs += ['Bootloader/Inc']
        else:
            flags += ['-DDEBUG', '--specs=nano.specs']
            include_dirs += ['Middlewares/Third_Party/FreeRTOS/Source/' + x for x in
                             ('include', 'CMSIS_RTOS_V2', 'portable/GCC/ARM_CM4F')]
        flags += ['-I' + d for d in include_dirs]
        jobs = []
        for source in sources:
            if not (FW / source).is_file():
                raise FileNotFoundError(source)
            obj = target_dir / 'obj' / (source + '.o')
            obj.parent.mkdir(parents=True, exist_ok=True)
            jobs.append((source, obj))
        def compile_one(job):
            source, obj = job
            language = (['-x', 'assembler-with-cpp',
                         f'-Wa,--debug-prefix-map={FW.as_posix()}=/omnihand-open/firmware']
                        if source.endswith('.s') else ['-std=gnu11'])
            return run([gcc, *flags, *language, '-c', source, '-o', str(obj)])
        with ThreadPoolExecutor(max_workers=args.jobs) as pool:
            diagnostics = list(pool.map(compile_one, jobs))
        stem = 'omnihand_bootloader' if boot else 'omnihand_app'
        elf = target_dir / (stem + '.elf')
        linker = 'Bootloader/STM32G474CETX_BOOT.ld' if boot else 'STM32G474CETX_FLASH.ld'
        objects = target_dir / 'objects.rsp'
        objects.write_text('\n'.join('"' + obj.as_posix() + '"' for _, obj in jobs), encoding='utf-8')
        link_flags = cpu + ['-T' + linker, '--specs=nano.specs', '--specs=nosys.specs',
                            '-Wl,--gc-sections', '-Wl,-Map=' + (target_dir / (stem+'.map')).as_posix()]
        diagnostics.append(run([gcc, '@' + str(objects), *link_flags,
                                '-Wl,--start-group', '-lc', '-lm', '-Wl,--end-group', '-o', str(elf)]))
        for fmt, extension in [('binary', '.bin'), ('ihex', '.hex')]:
            run([objcopy, '-O', fmt, str(elf), str(elf.with_suffix(extension))])
        binary = elf.with_suffix('.bin').read_bytes()
        base, limit = (0x08000000, 0x10800) if boot else (0x08011000, 0x37000)
        sp, reset = struct.unpack_from('<II', binary)
        if len(binary) > limit or not (0x20000000 < sp <= 0x20020000) or not reset & 1 or not (base <= reset-1 < base+len(binary)):
            raise RuntimeError(f'{target}: invalid image size or vector table')
        if not boot and (sp & 0x2FFE0000) != 0x20000000:
            raise RuntimeError('Application stack pointer is rejected by the bootloader')
        artifacts = [{'file':p.name, 'size':p.stat().st_size, 'sha256':hashlib.sha256(p.read_bytes()).hexdigest()}
                     for p in (elf, elf.with_suffix('.bin'), elf.with_suffix('.hex'))]
        report = {'target':target, 'source_baseline':'5f12bf0004265eac5e9cff883afeeed485658744',
                  'compiler':version, 'source_date_epoch':env['SOURCE_DATE_EPOCH'], 'optimization':'-Og' if boot else '-O0',
                  'float_abi':'soft' if boot else 'hard', 'flash_base':hex(base), 'flash_limit_bytes':limit,
                  'initial_sp':hex(sp), 'reset_vector':hex(reset), 'hardware_tested':False,
                  'artifacts':artifacts}
        (target_dir/'build-info.json').write_text(json.dumps(report, indent=2)+'\n', encoding='utf-8')
        (target_dir/'diagnostics.txt').write_text(''.join(diagnostics), encoding='utf-8')
        print(f'{target}: {len(binary)} bytes; vector table and Flash bounds OK')
        print(run([size, str(elf)]).strip())

if __name__ == '__main__':
    main()
