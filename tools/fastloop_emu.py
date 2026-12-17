#!/usr/bin/env python3
"""Стенд быстрого контура на ПК: прошивка для платы исполняется в эмуляторе ядра Cortex-M4
(unicorn), длительность обработчика АЦП считается по командам.

Зачем: на плате каждый замер — это перепрошивка и снятие питания. Здесь тот же двоичный
код, что пойдёт в чип, с той же калибровкой и параметрами (страницы данных flash, снятые
с платы), и простая модель мотора — обмотки, ЭДС, инерция.

Что считается: команды обработчика и оценка тактов по таблице длительностей Cortex-M4 с
поправками на чтение flash (подобраны по замерам на плате, см. doc/bringup.md). Оценка
годится для сравнения вариантов кода; окончательная цифра — только замер на плате.

Сценарий — список шагов:
  run:N            N периодов ШИМ
  en:0|1           вход EN (1 — мотор включить)
  cmd:имя|номер    команда (jog_pos, jog_neg, test_move, stop, tune, clear_fault …)
  set:адрес=знач   запись регистра хранения Modbus
  mark:имя         начать новый участок замера (итоги печатаются по участкам)
  par:имя,имя      напечатать параметры (без имён — все)
  spin:об/с        раскрутить модель мотора извне (вал ведут рукой)
  poke:ВЫР=ЗНАЧ    записать в переменную прошивки (ВЫР — выражение gdb, например
                   xrbus::g_xrbus.ena_); ЗНАЧ — число или @ВЫР (значение другой переменной)
  peek:ВЫР        напечатать переменную прошивки (целое со знаком по её размеру)
  bus:МКС[,V]      сборка «шина»: TIM5 идёт вместе с ШИМ, раз в МКС микросекунд узлу приходит
                   кадр (как от прерывания приёма), задание растёт на V/256 шага за цикл,
                   в поле скорости — V; bus:off — кадры прекратить

Пример:
  fastloop_emu.py --elf ~/build/servo42d-fw/target-swd/xr_servo_42d.elf --data datapages.bin \
      mark:off run:500 en:1 mark:enable run:3 mark:hold run:500 cmd:jog_pos mark:jog run:20000
"""
import argparse
import bisect
import math
import struct
import subprocess
import sys
from collections import defaultdict

from capstone import CS_ARCH_ARM, CS_MODE_MCLASS, CS_MODE_THUMB, Cs
from elftools.elf.elffile import ELFFile
from unicorn import (UC_ARCH_ARM, UC_HOOK_BLOCK, UC_HOOK_MEM_READ, UC_HOOK_MEM_UNMAPPED, UC_MODE_MCLASS,
                     UC_MODE_THUMB, Uc, UcError)
from unicorn.arm_const import (UC_ARM_REG_C1_C0_2, UC_ARM_REG_FPEXC, UC_ARM_REG_LR, UC_ARM_REG_PC,
                               UC_ARM_REG_SP, UC_CPU_ARM_CORTEX_M4)

FLASH, FLASH_SIZE = 0x08000000, 0x20000
DATA_PAGES = 0x0801E000
STOP = 0x00100000  # сюда «возвращаются» обработчики прерываний

PERIPH, PERIPH_SIZE = 0x40000000, 0x100000
TIM2, TIM3, TIM5 = 0x40000000, 0x40000400, 0x40000C00
GPIOA, GPIOB = 0x40010800, 0x40010C00
SPI1 = 0x40013000
ADC = 0x40020800
RCC = 0x40021000
SYSTICK_VAL = 0xE000E018
H_CMD = 0x0100
COMMANDS = {n: i for i, n in enumerate(
    "none save defaults calibrate clear_fault reboot service jog_pos jog_neg test_move stop erase_cal tune bootloader".split())}

ADC_VREF, ADC_FS = 3.3, 4096.0
AMP_PER_LSB = ADC_VREF / ADC_FS / (0.05 * 6.65)
VBUS_PER_LSB = ADC_VREF / ADC_FS * 16.4


class CycleModel:
    """Длительность команды в тактах ядра.

    База — таблица из описания Cortex-M4. Поправки на flash (один такт ожидания, предвыборка
    включена, кэш выключен): переход сбивает предвыборку, чтение константы из flash встаёт
    в очередь к той же памяти. Величины поправок подобраны по замерам на плате.
    """

    BRANCH_REFILL = 2   # перезаполнение конвейера
    FLASH_BRANCH = 1.1  # ожидание первой выборки после перехода
    FLASH_LITERAL = 0.3 # чтение константы из flash
    FLASH_SEQ = 0.0     # средняя нехватка предвыборки на команду при линейном исполнении
    APB1 = 9.5          # шина 16 МГц: два её такта и ожидание фронта
    APB2 = 4.5          # шина 32 МГц
    ADC = 6.0           # регистры АЦП: своя тактовая

    def __init__(self):
        self.cs = Cs(CS_ARCH_ARM, CS_MODE_THUMB | CS_MODE_MCLASS)
        self.cache = {}

    def block(self, uc, addr, size):
        """Блок линейного кода: (такты, команд, чтений констант, [(адрес, такты)])."""
        d = self.cache.get(addr)
        if d is None:
            cyc, lits, prev_mem, ins = 0.0, 0, False, []
            for i in self.cs.disasm(bytes(uc.mem_read(addr, size)), addr):
                cost, mem, lit = self.classify(i.mnemonic.split('.')[0], i.op_str)
                c = cost + self.FLASH_SEQ
                if mem and prev_mem and cost == 2:
                    c -= 1  # соседние обращения к памяти идут конвейером
                if lit:
                    c += self.FLASH_LITERAL
                    lits += 1
                prev_mem = mem
                cyc += c
                ins.append((i.address, c))
            d = self.cache[addr] = (cyc, len(ins), lits, ins)
        return d

    @staticmethod
    def classify(m, ops):
        """(такты, это обращение к памяти, чтение константы из flash)."""
        base = m.rstrip('s') if m not in ('bics', 'muls', 'cps', 'vmrs', 'ands', 'adcs', 'sbcs', 'orrs', 'eors',
                                          'lsls', 'lsrs', 'asrs', 'adds', 'subs', 'rsbs', 'negs', 'mvns',
                                          'movs', 'vabs') else m
        nreg = ops.count(',') + 1 if '{' in ops else 0
        if '-' in ops and '{' in ops:  # диапазон регистров: {s16-s23} либо {r4-r7, lr}
            inner = ops[ops.index('{') + 1:ops.index('}')]
            nreg = 0
            for part in inner.split(','):
                part = part.strip()
                if '-' in part:
                    a, b = part.split('-')
                    num = lambda r: int(''.join(ch for ch in r if ch.isdigit()))
                    nreg += num(b) - num(a) + 1
                else:
                    nreg += 1
        lit = '[pc' in ops
        if m in ('push', 'pop', 'vpush', 'vpop') or m.startswith(('ldm', 'stm')):
            return (1 + nreg, True, False)
        if m.startswith(('ldrd', 'strd')):
            return (3, True, lit)
        if m.startswith(('ldr', 'str', 'vldr', 'vstr')):
            return (2, True, lit)
        if m in ('vdiv', 'vsqrt'):
            return (14, False, False)
        if m in ('sdiv', 'udiv'):
            return (6, False, False)
        if m in ('vmla', 'vmls', 'vnmla', 'vnmls', 'vfma', 'vfms', 'vfnma', 'vfnms'):
            return (3, False, False)
        if m in ('tbb', 'tbh'):
            return (2, False, True)
        if m in ('mla', 'mls') or m.startswith(('umull', 'smull', 'umlal', 'smlal')):
            return (2 if m in ('mla', 'mls') else 1, False, False)
        if m in ('vmrs', 'vmsr'):
            return (1, False, False)
        return (1, False, False)


class Emu:
    def __init__(self, elf_path, data_path, args):
        self.args = args
        self.uc = uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        uc.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
        uc.mem_map(0x00100000, 0x1000)
        uc.mem_map(FLASH, FLASH_SIZE)
        uc.mem_map(0x1FFF0000, 0x10000)
        uc.mem_map(0x20000000, 0x8000)
        # Периферия — через mmio_map, не памятью с перехватами: в unicorn 2.1.4 перехват записи
        # внутри IT-блока сбивает следующий условный переход (`bne.w` приходил на 2 байта дальше).
        self.periph = bytearray(PERIPH_SIZE)
        uc.mmio_map(PERIPH, PERIPH_SIZE, self.mmio_read, None, self.mmio_write, None)
        uc.mem_map(0xE0000000, 0x100000)
        uc.mem_write(FLASH, b'\xff' * FLASH_SIZE)
        uc.mem_write(STOP, b'\xfe\xe7' * 8)  # b .

        self.sym = {}
        self.funcs = []
        with open(elf_path, 'rb') as f:
            elf = ELFFile(f)
            for seg in elf.iter_segments():
                if seg['p_type'] == 'PT_LOAD' and seg['p_filesz']:
                    uc.mem_write(seg['p_paddr'], seg.data())
            for s in elf.get_section_by_name('.symtab').iter_symbols():
                if s.name:
                    self.sym[s.name] = s['st_value']
                    if s['st_info']['type'] == 'STT_FUNC':
                        self.funcs.append((s['st_value'] & ~1, s['st_size'], s.name))
        self.funcs.sort()
        self.func_addrs = [f[0] for f in self.funcs]
        self.elf_path = elf_path
        if data_path:
            with open(data_path, 'rb') as f:
                uc.mem_write(DATA_PAGES, f.read())

        def find(prefix):
            hits = [v for k, v in self.sym.items() if prefix in k]
            if len(hits) != 1:
                sys.exit(f'символ {prefix}: найдено {len(hits)}')
            return hits[0]

        self.a_isr = self.sym['ADC_IRQHandler'] & ~1
        self.a_systick = self.sym['SysTick_Handler'] & ~1
        self.a_req = self.sym['g_swd_req']
        self.a_ctl = self.sym['g_ctl']
        self.a_lut = self.sym['g_enc_lut']
        self.a_par = self.sym['g_par']
        # Поля структуры board::g_fast — адреса даёт gdb.
        out = subprocess.run(['gdb-multiarch', '-q', '-batch', elf_path, '-ex', 'print/x &board::g_fast.cyc_max',
                              '-ex', 'print/x &board::g_fast.pwm_ar'], capture_output=True, text=True).stdout
        vals = [int(l.split('=')[1], 16) for l in out.splitlines() if l.startswith('$')]
        if len(vals) != 2:
            sys.exit('gdb не нашёл board::g_fast:\n' + out)
        self.a_cyc_max, self.a_pwm_ar = vals
        self.a_body = find('fast_bodyEv') & ~1

        # Команда WFI в main: точка, где фон ждёт прерывания.
        # При сборке с LTO функция main бывает встроена в обработчик сброса либо разбита на
        # части — ищем по всем функциям; команда WFI в прошивке одна.
        hits = set()
        for start, size, name in self.funcs:
            if size and FLASH <= start < FLASH + FLASH_SIZE:
                code = bytes(uc.mem_read(start, size))
                hits |= {start + k for k in range(0, size - 1, 2) if code[k:k + 2] == b'\x30\xbf'}
        if len(hits) != 1:
            sys.exit(f'команда WFI фона: найдено {len(hits)}')
        self.a_wfi = hits.pop()

        # Состояние «железа».
        self.cm = CycleModel()
        self.in_isr = False
        self.timed = False      # идёт счёт тактов: обмен SPI занимает время
        self.cyc = 0.0          # такты от входа в обработчик
        self.n_ins = 0
        self.prev_end = 0
        self.spi_ready = None
        self.spi_tx = []
        self.spi_rx = 0
        self.en_pin = False
        self.adc_ia = self.adc_ib = 2048
        self.adc_vbus = round(24.0 / VBUS_PER_LSB)
        self.enc_raw = 1000
        self.entry_ticks = 69   # вход в обработчик после вершины счётчика, отсчёты таймера (замер)
        self.by_func = defaultdict(float)
        self.by_addr = defaultdict(float)
        self.profile = False

        uc.hook_add(UC_HOOK_MEM_READ, self.on_systick, begin=SYSTICK_VAL, end=SYSTICK_VAL + 3)
        uc.hook_add(UC_HOOK_MEM_UNMAPPED, self.on_unmapped)
        self.code_hook = None

        # Сопроцессор: в unicorn регистров SCB нет — включаем напрямую.
        uc.reg_write(UC_ARM_REG_C1_C0_2, uc.reg_read(UC_ARM_REG_C1_C0_2) | (0xF << 20))
        uc.reg_write(UC_ARM_REG_FPEXC, 0x40000000)

        # Прошивка — за загрузчиком: её таблица векторов в начале образа (символ g_vectors).
        sp, reset = struct.unpack('<II', uc.mem_read(self.sym['g_vectors'], 8))
        uc.reg_write(UC_ARM_REG_SP, sp)
        self.boot(reset)

    # ------------------------------------------------------------ память и периферия
    def rd(self, a, n):
        if PERIPH <= a < PERIPH + PERIPH_SIZE:
            return int.from_bytes(self.periph[a - PERIPH:a - PERIPH + n], 'little')
        return int.from_bytes(self.uc.mem_read(a, n), 'little')

    def r32(self, a):
        return self.rd(a, 4)

    def w32(self, a, v):
        if PERIPH <= a < PERIPH + PERIPH_SIZE:
            self.periph[a - PERIPH:a - PERIPH + 4] = struct.pack('<I', v & 0xFFFFFFFF)
        else:
            self.uc.mem_write(a, struct.pack('<I', v & 0xFFFFFFFF))

    def mmio_read(self, uc, off, size, user):
        self.on_read(uc, None, PERIPH + off, size, 0, None)
        return int.from_bytes(self.periph[off:off + size], 'little')

    def mmio_write(self, uc, off, size, value, user):
        self.periph[off:off + size] = (value & ((1 << (8 * size)) - 1)).to_bytes(size, 'little')
        self.on_write(uc, None, PERIPH + off, size, value, None)

    def rf(self, a):
        return struct.unpack('<f', self.uc.mem_read(a, 4))[0]

    def bus(self, addr):
        # Обращение к периферии: мост APB держит ядро два такта своей шины.
        if not self.timed:
            return
        if addr < 0x40010000:
            self.cyc += CycleModel.APB1
            self.parts[3] += 1
        elif addr < 0x40018000:
            self.cyc += CycleModel.APB2
            self.parts[4] += 1
        else:
            self.cyc += CycleModel.ADC
            self.parts[5] += 1

    def on_read(self, uc, access, addr, size, value, user):
        a = addr & ~3
        self.bus(addr)
        if a == TIM3 + 0x24 and self.timed:
            self.win.append(self.cyc)
        if a == ADC + 0x00:
            self.w32(a, 0x02)  # ENDC; JENDC нет — следующая группа ещё не готова
        elif a == ADC + 0x3C:
            self.w32(a, self.adc_ia)
        elif a == ADC + 0x40:
            self.w32(a, self.adc_ib)
        elif a == ADC + 0x4C:
            self.w32(a, self.adc_vbus)
        elif a == ADC + 0x58:
            self.w32(a, self.r32(a) | 0x20)
        elif a == ADC + 0x08:
            self.w32(a, self.r32(a) & ~0x0C)
        elif a == SPI1 + 0x08:
            ready = self.spi_ready is not None and (not self.timed or self.cyc >= self.spi_ready)
            self.w32(a, 0x02 | (0x01 if ready else 0))
        elif a == SPI1 + 0x0C:
            self.w32(a, self.spi_rx)
            self.spi_ready = None
        elif a == TIM3 + 0x24 or a == TIM3 + 0x00:
            ar = struct.unpack('<H', uc.mem_read(self.a_pwm_ar, 2))[0]
            t = self.entry_ticks + int(self.cyc) // 2 if self.in_isr else self.entry_ticks
            t %= 2 * ar
            down = t < ar
            if a == TIM3 + 0x24:
                self.w32(a, ar - t if down else t - ar)
            else:
                self.w32(a, (self.r32(a) & ~0x10) | (0x10 if down else 0))
        elif a == RCC + 0x00:
            self.w32(a, self.r32(a) | 0x02000002)
        elif a == RCC + 0x04:
            v = self.r32(a)
            self.w32(a, (v & ~0xC) | ((v & 3) << 2))
        elif a == GPIOA + 0x10:
            self.w32(a, 0xFFFF)  # кнопки не нажаты
        elif a == GPIOB + 0x10:
            self.w32(a, 0xFF7F | (0 if self.en_pin else 0x80))  # EN: активный уровень — низкий

    def on_unmapped(self, uc, access, addr, size, value, user):
        # Обращение мимо карты памяти: напечатать адрес (pc у unicorn в этот момент — начало блока).
        print(f'обращение мимо памяти: адрес {addr:#x}, размер {size}', file=sys.stderr)
        return False

    def on_systick(self, uc, access, addr, size, value, user):
        # Системный таймер: счёт вниз, 64 000 тактов на оборот.
        self.w32(SYSTICK_VAL, (40000 - int(self.cyc)) % 64000 if self.timed else 40000)

    def on_write(self, uc, access, addr, size, value, user):
        self.bus(addr)
        if (addr & ~3) == SPI1 + 0x0C:
            # Байт идёт 8 тактов по 8 МГц = 64 такта ядра, плюс такт-другой на запуск.
            self.spi_ready = self.cyc + 66
            self.spi_tx.append(value & 0xFF)
            n = len(self.spi_tx)
            word = (self.enc_raw << 2) & 0xFFFC
            word |= bin(word).count('1') & 1  # чётная чётность по 16 битам
            self.spi_rx = {1: 0xFF, 2: word >> 8, 3: word & 0xFF}.get(n, 0)

    # ------------------------------------------------------------------- исполнение
    def boot(self, reset):
        uc = self.uc
        try:
            uc.emu_start(reset | 1, self.a_wfi, count=30_000_000)
        except UcError as e:
            sys.exit(f'запуск: {e}, pc={uc.reg_read(UC_ARM_REG_PC):#x}')
        if uc.reg_read(UC_ARM_REG_PC) != self.a_wfi:
            sys.exit(f'запуск не дошёл до фона: pc={uc.reg_read(UC_ARM_REG_PC):#x}')

    def call_irq(self, addr):
        uc = self.uc
        ctx = uc.context_save()
        uc.reg_write(UC_ARM_REG_LR, STOP | 1)
        try:
            uc.emu_start(addr | 1, STOP, count=2_000_000)
        except UcError as e:
            sys.exit(f'обработчик {addr:#x}: {e}, pc={uc.reg_read(UC_ARM_REG_PC):#x}')
        if uc.reg_read(UC_ARM_REG_PC) != STOP:
            sys.exit(f'обработчик {addr:#x} не вернулся: pc={uc.reg_read(UC_ARM_REG_PC):#x}')
        uc.context_restore(ctx)

    def background(self):
        uc = self.uc
        try:
            uc.emu_start((self.a_wfi + 2) | 1, self.a_wfi, count=20_000_000)
        except UcError as e:
            sys.exit(f'фон: {e}, pc={uc.reg_read(UC_ARM_REG_PC):#x}')
        if uc.reg_read(UC_ARM_REG_PC) != self.a_wfi:
            sys.exit(f'фон завис: pc={uc.reg_read(UC_ARM_REG_PC):#x}')

    def on_block(self, uc, addr, size, user):
        if not self.timed:
            return
        cyc, n, lits, ins = self.cm.block(uc, addr, size)
        k = self.parts
        k[0] += cyc
        k[1] += lits
        if addr != self.prev_end:
            br = CycleModel.BRANCH_REFILL + CycleModel.FLASH_BRANCH
            cyc += br
            k[2] += 1
            if self.profile:
                self.by_addr[addr] += br
        self.prev_end = addr + size
        self.cyc += cyc
        self.n_ins += n
        if self.profile:
            for a, c in ins:
                self.by_addr[a] += c

    def fast_isr(self, measure=True):
        """Один период: обработчик АЦП. Возвращает (команд, тактов)."""
        uc = self.uc
        self.in_isr = True
        self.timed = measure
        self.cyc = 0.0
        self.n_ins = 0
        self.prev_end = self.a_isr
        self.spi_tx = []
        self.spi_ready = None
        self.parts = [0.0, 0, 0, 0, 0, 0]  # база, константы, переходы, APB1, APB2, АЦП
        self.win = []
        if measure and self.code_hook is None:
            # Перехват ставится один раз и навсегда: блоки, оттранслированные без него,
            # эмулятор не пересобирает — поэтому заодно сбрасывается кэш трансляции.
            self.code_hook = uc.hook_add(UC_HOOK_BLOCK, self.on_block, begin=FLASH, end=FLASH + FLASH_SIZE)
            uc.ctl_flush_tb()
        self.call_irq(self.a_isr)
        self.in_isr = self.timed = False
        win = self.win[-1] - self.win[0] if len(self.win) >= 2 else 0.0
        return self.n_ins, self.cyc, win, tuple(self.parts)

    def mailbox(self, addr, value):
        self.w32(self.a_req, 0x80000000 | (addr << 16) | (value & 0xFFFF))

    # ------------------------------------------------------------------ итоги
    def func_of(self, addr):
        i = bisect.bisect_right(self.func_addrs, addr) - 1
        if i >= 0 and addr < self.funcs[i][0] + max(self.funcs[i][1], 2):
            return self.funcs[i][2]
        return f'{addr:#x}'


class Motor:
    """Двухфазный мотор: обмотки R-L с ЭДС, момент от тока q, инерция. Шаг — период ШИМ."""

    def __init__(self, emu):
        self.e = e = emu
        par = lambda name: None
        self.ia = self.ib = 0.0
        self.w = 0.0       # об/с
        self.th = 0.3      # обороты, в электрически положительную сторону
        self.w_ext = None
        # Обратная таблица энкодера: истинный угол (1/65536 оборота) → сырой код.
        lut = struct.unpack('<256H', e.uc.mem_read(e.a_lut, 512))
        self.lut = lut
        pts = []
        for i in range(256):
            a, b = lut[i], lut[(i + 1) & 255]
            d = ((b - a + 32768) & 0xFFFF) - 32768
            for f in range(0, 64, 4):
                pts.append(((a + d * f / 64.0) % 65536.0, i * 64 + f))
        pts.sort()
        self.inv_keys = [p[0] for p in pts]
        self.inv_vals = [p[1] for p in pts]

    def configure(self, r, l, psi, pp, accel_a, friction=0.05):
        self.r, self.l, self.psi, self.pp, self.k = r, l, psi, pp, accel_a
        self.friction = friction  # А: сухое трение в единицах тока q

    def raw(self):
        key = (self.th % 1.0) * 65536.0
        i = bisect.bisect_left(self.inv_keys, key) % len(self.inv_keys)
        return self.inv_vals[i] & 0x3FFF

    def step(self, duty, ar, vbus, dt, sub=8):
        va = (duty[0] - duty[1]) / ar * vbus
        vb = (duty[2] - duty[3]) / ar * vbus
        h = dt / sub
        for _ in range(sub):
            te = 2 * math.pi * self.pp * self.th
            s, c = math.sin(te), math.cos(te)
            we = 2 * math.pi * self.pp * self.w
            self.ia += h * (va - self.r * self.ia + self.psi * we * s) / self.l
            self.ib += h * (vb - self.r * self.ib - self.psi * we * c) / self.l
            if self.w_ext is None:
                iq = -self.ia * s + self.ib * c
                fr = self.friction * (1 if self.w > 0 else -1 if self.w < 0 else 0)
                if self.w == 0.0 and abs(iq) < self.friction:
                    acc = 0.0
                else:
                    acc = self.k * (iq - fr)
                self.w += h * acc
            else:
                self.w = self.w_ext
            self.th += h * self.w


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--elf', required=True)
    ap.add_argument('--data', help='страницы данных flash (8 КБ с адреса 0x0801E000), снятые с платы')
    ap.add_argument('--profile', help='участок, для которого печатать разбивку по функциям')
    ap.add_argument('--lines', action='store_true', help='разбивка по встроенным функциям (addr2line)')
    ap.add_argument('--top', type=int, default=25)
    ap.add_argument('--dump', help='файл: такты на период по адресам команд (для участка --profile)')
    ap.add_argument('--worst', type=int, default=0, help='показать N самых длинных периодов участка')
    ap.add_argument('--parts', action='store_true', help='составляющие оценки тактов')
    ap.add_argument('--trace', type=int, default=0, help='печатать состояние каждые N периодов')
    ap.add_argument('steps', nargs='*')
    args = ap.parse_args()

    e = Emu(args.elf, args.data, args)
    uc = e.uc
    ar = struct.unpack('<H', uc.mem_read(e.a_pwm_ar, 2))[0]
    f_ctl = 32e6 / (2 * ar)
    per_ms = round(f_ctl / 1000)
    reg = {}
    try:
        import json, os
        with open(os.path.join(os.path.dirname(__file__), 'regmap.json')) as f:
            reg = json.load(f)
    except OSError:
        pass

    m = Motor(e)
    period = 0
    duty = (0, 0, 0, 0)
    stats = {}
    order = []
    cur = None

    bus = None  # имитация кадров шины: {'step': тиков TIM5 на кадр, 'v': …, 't': …, 'next': …, 'tgt': …}
    tim5_per = 32e6 / f_ctl

    def bus_frame():
        b = bus
        b['tgt'] = (b['tgt'] + b['v']) & 0xFFFFFFFF
        t0 = int(b['t']) & 0xFFFFFFFF
        st = struct.pack('<II', t0, b['tgt'])
        if b['staged_n'] >= 10:
            st += struct.pack('<h', max(-32768, min(32767, round(b['v'] / 16))))
        uc.mem_write(b['staged'], st)
        e.w32(b['seq'], (e.r32(b['seq']) + 1) & 0xFFFFFFFF)

    def one_period(measure):
        nonlocal period, duty
        if bus is not None:
            bus['t'] += tim5_per
            e.w32(TIM5 + 0x24, int(bus['t']) & 0xFFFF)
            if bus['step'] and bus['t'] >= bus['next']:
                bus['next'] += bus['step']
                bus_frame()
        e.adc_ia = max(0, min(4095, round(2048 - m.ia / AMP_PER_LSB)))
        e.adc_ib = max(0, min(4095, round(2048 + m.ib / AMP_PER_LSB)))
        e.enc_raw = m.raw()
        res = e.fast_isr(measure)
        new_duty = tuple(e.rd(TIM3 + 0x34 + 4 * k, 2) for k in range(4))
        duty = new_duty  # записанное в начале обработчика действует до следующей вершины
        if hasattr(m, 'r'):
            m.step(duty, ar, 24.0, 1.0 / f_ctl)
        period += 1
        if period % per_ms == 0:
            e.call_irq(e.a_systick)
            e.background()
        return res

    # Запуск: замер смещений усилителей (мост в тормозе).
    while uc.mem_read(e.a_ctl, 1)[0] == 0 and period < 20000:  # State::init
        one_period(False)
    par = {p['name']: struct.unpack('<H', uc.mem_read(e.a_par + 2 * p['addr'], 2))[0] for p in reg.get('params', [])}
    m.configure(par['R phase'] * 1e-3, par['L phase'] * 1e-5, max(par['Flux'], 1000) * 1e-6, par['Pole pairs'],
                par['Accel/Amp'])
    print(f'f_ctl {f_ctl:.0f} Гц, AR {ar}, запуск {period} периодов, R {m.r:.2f} Ом, L {m.l * 1e3:.2f} мГн, '
          f'поток {m.psi * 1e3:.2f} мВб, ускорение {m.k:.0f} (об/с²)/А, состояние {uc.mem_read(e.a_ctl, 1)[0]}')

    fields = {}
    if args.trace:
        out = subprocess.run(['gdb-multiarch', '-q', '-batch', args.elf] + sum(
            [['-ex', f'print/d (int)&g_ctl.{f} - (int)&g_ctl'] for f in ('pos_err', 'iq_ref', 'id_ref', 'obs.w')], []),
            capture_output=True, text=True).stdout
        offs = [int(l.split('=')[1]) for l in out.splitlines() if l.startswith('$')]
        fields = dict(zip(('pos_err', 'iq_ref', 'id_ref', 'w'), offs))

    def state_line():
        st = uc.mem_read(e.a_ctl, 1)[0]
        s = f'{period:7d} сост {st} аварии {e.r32(e.a_ctl + 4):#x} калибр {uc.mem_read(e.a_ctl + 12, 1)[0]} enc_err {e.r32(e.a_ctl + 60)} raw {struct.unpack("<H", uc.mem_read(e.a_ctl + 56, 2))[0]} мотор: w {m.w * 60:8.1f} об/мин ia {m.ia:+.3f} ib {m.ib:+.3f}'
        for k, o in fields.items():
            v = e.rf(e.a_ctl + o)
            s += f' {k} {v * 360 if k == "pos_err" else v:+.3f}'
        return s

    def run(n):
        for _ in range(n):
            res = one_period(cur is not None)
            if cur is not None:
                stats[cur].append(res + (period,))
            if args.trace and period % args.trace == 0:
                print(state_line())

    def mailbox(addr, value):
        e.mailbox(addr, value)
        for _ in range(100):  # фон забирает запрос раз в миллисекунду
            run(per_ms)
            if e.r32(e.a_req) == 0:
                return
        sys.exit('фон не забрал запрос')

    for step in args.steps:
        op, _, arg = step.partition(':')
        if op == 'mark':
            cur = arg
            if cur not in stats:
                stats[cur] = []
                order.append(cur)
            e.profile = cur == args.profile
        elif op == 'run':
            run(int(arg))
        elif op == 'en':
            e.en_pin = arg == '1'
        elif op == 'cmd':
            mailbox(H_CMD, reg.get('commands', COMMANDS).get(arg) if not arg.isdigit() else int(arg))
        elif op == 'set':
            a, _, v = arg.partition('=')
            mailbox(int(a) if a.isdigit() else next(p['addr'] for p in reg['params'] if p['name'] == a), int(v))
        elif op == 'par':
            print(f'{period:7d} параметры: ' + ', '.join(
                f"{p['name']} = {struct.unpack('<H', uc.mem_read(e.a_par + 2 * p['addr'], 2))[0]}"
                for p in reg['params'] if not arg or p['name'] in arg.split(',')))
        elif op == 'spin':
            m.w_ext = None if arg == 'off' else float(arg)
        elif op == 'bus':
            if bus is None:
                out = subprocess.run(['gdb-multiarch', '-q', '-batch', args.elf,
                                      '-ex', 'print/x (unsigned)&xrbus::g_xrbus.staged_',
                                      '-ex', 'print sizeof(xrbus::g_xrbus.staged_)',
                                      '-ex', 'print/x (unsigned)&xrbus::g_xrbus.seq_'],
                                     capture_output=True, text=True).stdout
                v = [l.split('=')[1].strip() for l in out.splitlines() if l.startswith('$')]
                if len(v) != 3:
                    sys.exit('gdb не нашёл xrbus::g_xrbus (сборка не «шина»?):\n' + out)
                bus = {'staged': int(v[0], 16), 'staged_n': int(v[1]), 'seq': int(v[2], 16), 't': 0.0, 'tgt': 0}
            if arg == 'off':
                bus['step'] = 0
            else:
                us, _, vv = arg.partition(',')
                bus['step'] = float(us) * 32.0
                bus['v'] = int(vv or 0)
                bus['next'] = bus['t'] + bus['step']
        elif op in ('poke', 'peek'):
            dst, _, src = arg.partition('=')
            def where(expr):
                out = subprocess.run(['gdb-multiarch', '-q', '-batch', args.elf, '-ex', f'print/x (unsigned)&({expr})',
                                      '-ex', f'print sizeof({expr})'], capture_output=True, text=True).stdout
                v = [l.split('=')[1].strip() for l in out.splitlines() if l.startswith('$')]
                if len(v) != 2:
                    sys.exit(f'gdb не нашёл {expr}:\n{out}')
                return int(v[0], 16), int(v[1])
            a, n = where(dst)
            if op == 'peek':
                print(f'{period:7d} {dst} = {int.from_bytes(uc.mem_read(a, n), "little", signed=True)}')
                continue
            if src.startswith('@'):
                sa, sn = where(src[1:])
                val = int.from_bytes(uc.mem_read(sa, sn), 'little')
            else:
                val = int(src, 0)
            uc.mem_write(a, (val & ((1 << (8 * n)) - 1)).to_bytes(n, 'little'))
            print(f'{period:7d} poke {dst} = {val:#x}')
        else:
            sys.exit(f'неизвестный шаг: {step}')

    print(state_line())
    print(f'наибольшая длительность по счёту самой прошивки: {e.r32(e.a_cyc_max)} тактов')
    print(f'{"участок":12s} {"периодов":>8s} {"команд":>14s} {"такты: среднее":>15s} {"макс":>6s} {"от периода":>10s}')
    for name in order:
        st = stats[name]
        if not st:
            continue
        ni = [x[0] for x in st]
        cy = [x[1] for x in st]
        print(f'{name:12s} {len(st):8d} {sum(ni) / len(ni):8.0f}…{max(ni):<5d} {sum(cy) / len(cy):15.0f} {max(cy):6.0f}'
              f' {100 * (max(cy) + 2 * e.entry_ticks) / (4 * ar):9.0f}%')
        if args.worst:
            top = sorted(st, key=lambda x: -x[1])[:args.worst]
            print('    самые длинные периоды: ' + ', '.join(f'{x[4]}: {x[1]:.0f}' for x in top))
        if args.parts:
            n = len(st)
            wn = sum(x[2] for x in st) / n
            pp = [sum(x[3][k] for x in st) / n for k in range(6)]
            print(f'    между замерами прошивки {wn:.0f}; база {pp[0]:.0f}, констант {pp[1]:.1f}, переходов {pp[2]:.1f}, '
                  f'APB1 {pp[3]:.1f}, APB2 {pp[4]:.1f}, АЦП {pp[5]:.1f}')

    if args.profile and e.by_addr:
        n = len(stats[args.profile])
        if args.dump:
            with open(args.dump, 'w') as f:
                for a in sorted(e.by_addr):
                    f.write(f'{a:x} {e.by_addr[a] / n:.2f}\n')
        agg = defaultdict(float)
        if args.lines:
            addrs = sorted(e.by_addr)
            out = subprocess.run(['arm-none-eabi-addr2line', '-f', '-i', '-C', '-a', '-e', args.elf] +
                                 [f'{a:#x}' for a in addrs], capture_output=True, text=True).stdout.splitlines()
            for k, line in enumerate(out):
                if line.startswith('0x'):  # за адресом — имя самой внутренней встроенной функции
                    agg[out[k + 1].split('(')[0]] += e.by_addr[int(line, 16)]
        else:
            for a, c in e.by_addr.items():
                agg[e.func_of(a)] += c
        tot = sum(agg.values())
        print(f'\nучасток {args.profile}: {tot / n:.0f} тактов на период, по функциям:')
        for name, c in sorted(agg.items(), key=lambda x: -x[1])[:args.top]:
            print(f'  {c / n:7.1f} {100 * c / tot:5.1f}%  {name}')


if __name__ == '__main__':
    main()
