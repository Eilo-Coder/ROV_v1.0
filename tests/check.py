"""From project root: python tests/check.py (Python 3 and native GCC)."""
import re
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory

rtos = Path('Core/Src/freertos.c').read_text(encoding='utf8')
queues = dict(re.findall(r'(\w+) = osMessageQueueNew\s*\((\d+),', rtos))
errors = []
for file, token in [
    ('Application/Src/tasks/control_task.c', 'motion_valid'),
    ('Application/Src/tasks/led_task.c', 'xQueuePeek(RovStatusQueueHandle'),
    ('Application/Src/tasks/move_task.c', 'imu_status |= RovInit'),
    ('Application/Src/tasks/move_task.c', 'Move_CheckSafety('),
    ('Application/Src/tasks/ano_receive_task.c', 'ANO_FRAME_ID_REMOTE'),
]:
    if token not in Path(file).read_text(encoding='utf8'):
        errors.append(f'{file}: missing {token}')
for path in Path('Application/Src/tasks').glob('*.c'):
    src = path.read_text(encoding='utf8')
    for q in set(re.findall(r'xQueueOverwrite\(\s*(\w+)', src)):
        if queues.get(q) != '1':
            errors.append(f'{path}: overwrite on {q} length {queues.get(q)}')
    if 'osDelayUntil(tick);' in src:
        errors.append(f'{path}: missed deadline ignored')
for file, pattern in [
    ('BSP/Src/bsp_adc.c', r'__HAL_DMA_DISABLE_IT.*DMA_IT_HT.*DMA_IT_TC'),
    ('BSP/Src/bsp_uart.c', r'void HAL_UARTEx_RxEventCallback'),
    ('Application/Src/tasks/pressure_task.c', r'if \(!.*MS5837_Init\('),
    ('Application/Src/tasks/imu_task.c', r'if \(BMI088_CalibrateGyro'),
    ('Core/Src/freertos.c', r'g_rov_fault'),
    ('Application/Src/tasks/led_task.c', r'prs.connect_sta == 0U'),
]:
    if not re.search(pattern, Path(file).read_text(encoding='utf8')):
        errors.append(f'{file}: missing {pattern}')
timer = Path('Core/Src/tim.c').read_text(encoding='utf8')
for name, value in [('Direction','DMA_MEMORY_TO_PERIPH'), ('Mode','DMA_NORMAL'),
                    ('MemDataAlignment','DMA_MDATAALIGN_HALFWORD'),
                    ('PeriphDataAlignment','DMA_PDATAALIGN_HALFWORD'), ('MemInc','DMA_MINC_ENABLE')]:
    if len(re.findall(r'hdma_tim[13]_ch\w+\.Init\.' + name + ' = ' + value + ';', timer)) != 8:
        errors.append(f'TIM1/TIM3 require 8 channels with {name} {value}')
if 'HAL_CAN_ActivateNotification' in Path('BSP/Src/bsp_can.c').read_text(encoding='utf8') and not any(
        'HAL_CAN_RxFifo0MsgPendingCallback' in p.read_text(encoding='utf8') for p in Path('BSP/Src').glob('*.c')):
    errors.append('CAN FIFO0 pending interrupt enabled with no consumer')
with TemporaryDirectory() as tmp:
    exe = Path(tmp) / 'regression.exe'
    for fuzzy in (0, 1):
        subprocess.run(['gcc', '-std=c11', '-Wall', '-Wextra', '-Werror',
                        '-Wno-pointer-to-int-cast', f'-DUSE_FUZZY_DEPTH={fuzzy}', '-Itests/fakes', '-IBSP/Inc',
                        '-IApplication/Inc', '-IComponents/Device/Inc', '-IComponents/Algorithm/Inc', '-IApplication/Inc/tasks', 'Components/Device/Src/AnoDT.c',
                        'tests/regression.c', 'Components/Algorithm/Src/FuzzyPID.c', 'Components/Device/Src/MiniPC.c',
                        'Components/Device/Src/Remote_Control.c', 'Components/Algorithm/Src/PID.c',
                        'Components/Algorithm/Src/LPF.c', '-lm', '-o', str(exe)], check=True)
        if subprocess.run([str(exe)]).returncode:
            errors.append('native regression failed')
    subprocess.run(['gcc', '-std=c11', '-Wall', '-Wextra', '-Werror',
                    '-Itests/fakes', '-IBSP/Inc', '-IApplication/Inc',
                    'tests/uart.c', 'BSP/Src/bsp_uart.c', '-o', str(exe)], check=True)
    if subprocess.run([str(exe)]).returncode:
        errors.append('UART stress failed')
    for ref in ('0', '1013'):
        subprocess.run(['gcc', '-std=c11', '-Wall', '-Wextra', '-Werror',
                        '-Itests/fakes', '-IBSP/Inc', '-IApplication/Inc',
                        '-IComponents/Device/Inc', '-DSURFACE_REFERENCE_MBAR=' + ref,
                        'tests/pressure.c', '-lm', '-o', str(exe)], check=True)
        if subprocess.run([str(exe)]).returncode:
            errors.append('MS5837 reference test failed: ' + ref)
if errors:
    raise SystemExit('\n'.join(errors))
print('PASS: RTOS queue and scheduling checks, native firmware regressions')
