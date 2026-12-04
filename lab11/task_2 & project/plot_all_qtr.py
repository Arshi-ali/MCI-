"""Five live STM32 balance plots in one window; one UART connection."""
import argparse
import csv
import math
import time
from datetime import datetime
from pathlib import Path

FIELDS = ('accel_angle_deg', 'gyro_rate_dps', 'filtered_angle_deg',
          'error_deg', 'p_term', 'd_term', 'i_term', 'command',
          'controller_enabled', 'right_pwm', 'i2c_errors', 'left_pwm',
          'mcu_tick_ms', 'qtr_black_mask', 'qtr_valid', 'qtr_line_found')

PLOTS = {
    '01': ('Accelerometer angle vs filtered angle', 'Angle (deg)',
           [('accel_angle_deg', 'Accelerometer angle', '-'), ('filtered_angle_deg', 'Filtered angle', '-')]),
    '02': ('Gyroscope angular velocity', 'Angular velocity (deg/s)',
           [('gyro_rate_dps', 'Gyroscope rate', '-')]),
    '03': ('PID setpoint vs actual angle', 'Angle (deg)',
           [('setpoint_deg', 'PID setpoint', '--'), ('filtered_angle_deg', 'Actual filtered angle', '-')]),
    '04': ('Motor PWM response', 'Signed PWM (timer counts)',
           [('right_pwm', 'Right motor PWM', '-'), ('left_pwm', 'Left motor PWM', '--'), ('command', 'PID command before PWM mapping', ':')]),
    '05': ('Disturbance recovery', 'Angle (deg)',
           [('setpoint_deg', 'PID setpoint', '--'), ('filtered_angle_deg', 'Actual filtered angle', '-')]),
}


def parse_line(line):
    """Return parsed telemetry or None for startup/malformed lines."""
    parts = line.strip().split(',')
    if len(parts) != len(FIELDS):
        return None
    try:
        vals = [float(p) for p in parts]
    except ValueError:
        return None
    if not all(math.isfinite(v) for v in vals):
        return None
    if any(not vals[i].is_integer() for i in range(8, 16)):
        return None
    if any(vals[i] not in (0, 1) for i in (8, 14, 15)):
        return None
    if not (0 <= vals[10] <= 0xFFFFFFFF and
            0 <= vals[12] <= 0xFFFFFFFF and 0 <= vals[13] <= 255):
        return None
    row = dict(zip(FIELDS, vals))
    for key in FIELDS[8:]:
        row[key] = int(row[key])
    # pid.c: error = measured angle - target (wrapped to +/-180 degrees).
    # Disabled control resets the error, so its target cannot be inferred.
    row['setpoint_deg'] = vals[2] - vals[3] if vals[8] else math.nan
    return row


def main():
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    import serial
    from serial.tools import list_ports

    ap = argparse.ArgumentParser(description="MCI: five live telemetry plots")
    ap.add_argument('--port', default='COM11', help='Serial port (default COM11)')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--duration', type=float, default=0, help='Stop after N seconds of data; 0 = manual close')
    ap.add_argument('--output', default='results', help='Folder for CSV and PNG')
    ap.add_argument('--list-ports', action='store_true')
    args = ap.parse_args()
    if args.list_ports:
        for port in list_ports.comports():
            print(f'{port.device}: {port.description}')
        return
    if args.duration < 0:
        ap.error('--duration must be nonnegative')
    try:
        ser = serial.Serial(args.port, args.baud, timeout=0)
    except serial.SerialException as exc:
        raise SystemExit(f'Cannot open {args.port}: {exc}\nClose VS Code Serial Monitor/other plots and check the COM port.')
    rows = []
    marks = []
    buf = bytearray()
    first_host = None
    previous_tick = None
    elapsed_tick = 0
    schema = None
    discarded = 0
    # First line might start in the middle of a CSV frame.
    skip_first = True
    fig = plt.figure(figsize=(15, 9))
    grid = fig.add_gridspec(3, 2)
    axes = {
        '01': fig.add_subplot(grid[0, 0]),
        '02': fig.add_subplot(grid[0, 1]),
        '03': fig.add_subplot(grid[1, 0]),
        '04': fig.add_subplot(grid[1, 1]),
        '05': fig.add_subplot(grid[2, 0]),
    }
    lines = {}
    for which, ax in axes.items():
        title, ylabel, traces = PLOTS[which]
        ax.set(title=f'{which} - {title}', xlabel='Time (s)', ylabel=ylabel)
        for key, label, style in traces:
            lines[which, key] = ax.plot([], [], style, linewidth=1.3, label=label)[0]
        ax.grid(True, alpha=.3)
        ax.legend(loc='upper right', fontsize=8)
        ax.set_xlim(0, 5)
        if which == '04':
            ax.set_ylim(-1100, 1100)
    fig.suptitle('MCI Self-Balancing Robot | Live Telemetry', fontsize=15)
    status = fig.text(.02, .015, 'Waiting for telemetry... Hold robot upright and reset if needed.', fontsize=9)
    fig.tight_layout(rect=(0, .04, 1, .95))
    print(f'Listening on {args.port} at {args.baud}. Close the window to save all five plots and CSV.')
    print('Expected 16 numeric CSV fields; press D to mark a disturbance.')

    def key_event(event):
        if event.key and event.key.lower() == 'd' and rows:
            ax = axes['05']
            t = rows[-1]['time_s']
            marks.append(t)
            ax.axvline(t, linestyle=':', color='0.35', label='_nolegend_')
            ax.annotate(f'Push {len(marks)}', xy=(t, .94), xycoords=('data', 'axes fraction'),
                        xytext=(4, 0), textcoords='offset points', fontsize=9)
            fig.canvas.draw_idle()
    fig.canvas.mpl_connect('key_press_event', key_event)

    def update(_):
        nonlocal first_host, previous_tick, elapsed_tick, schema, discarded, skip_first
        try:
            buf.extend(ser.read(ser.in_waiting or 1))
        except (serial.SerialException, OSError) as exc:
            print(f'Serial connection lost: {exc}')
            plt.close(fig)
            return tuple(lines.values())
        while b'\n' in buf:
            raw, _, rest = buf.partition(b'\n')
            buf[:] = rest
            text = raw.decode('ascii', errors='replace').strip()
            if skip_first:
                skip_first = False
                if not text.startswith('UPRIGHT_REFERENCE,'):
                    continue
            if text.startswith('UPRIGHT_REFERENCE,'):
                print(text)
                if rows:
                    print('MCU restarted during capture. Close this plot and start a fresh capture.')
                    plt.close(fig)
                    return tuple(lines.values())
                continue
            row = parse_line(text)
            if row is None:
                discarded += 1
                continue
            now = time.monotonic()
            tick = row['mcu_tick_ms']
            current_schema = 16
            if schema is None:
                schema = current_schema
                first_host = now
            if schema != current_schema:
                discarded += 1
                continue
            if tick is not None:
                if previous_tick is not None:
                    delta = (tick - previous_tick) & 0xFFFFFFFF
                    if delta > 0x7FFFFFFF:
                        print('MCU timestamp reset. Saving this capture; run again for a new session.')
                        plt.close(fig)
                        return tuple(lines.values())
                    elapsed_tick += delta
                previous_tick = tick
                t = elapsed_tick / 1000.0
            else:
                t = now - first_host
            row['time_s'] = t
            row['time_source'] = 'mcu_tick' if tick is not None else 'host_arrival'
            rows.append(row)
        if len(buf) > 4096:
            buf.clear()
            discarded += 1
        if rows:
            ts = [r['time_s'] for r in rows]
            for (which, key), line in lines.items():
                line.set_data(ts, [r[key] for r in rows])
            for which, ax in axes.items():
                ax.relim()
                if which != '04':
                    ax.autoscale_view(scalex=False, scaley=True)
                ax.set_xlim(0, max(5, ts[-1] * 1.02))
            last = rows[-1]
            source = 'MCU time'
            status.set_text(f'{len(rows)} frames | {source} | enabled={int(last["controller_enabled"])} | I2C errors={int(last["i2c_errors"])} | skipped={discarded}' + f' | QTR valid={last["qtr_valid"]} line={last["qtr_line_found"]} | D: mark push')
            if args.duration and ts[-1] >= args.duration:
                plt.close(fig)
        return tuple(lines.values())

    animation = FuncAnimation(fig, update, interval=50, blit=False, cache_frame_data=False)
    try:
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        if animation.event_source is not None:
            animation.event_source.stop()
        ser.close()
        if not rows:
            print('No valid telemetry captured; no files saved.')
        else:
            out = Path(args.output)
            out.mkdir(parents=True, exist_ok=True)
            stem = out / f'all_plots_{datetime.now():%Y%m%d_%H%M%S_%f}'
            csv_path = stem.with_suffix('.csv')
            png_path = stem.with_suffix('.png')
            columns = ('time_s', 'time_source') + FIELDS + ('setpoint_deg',)
            with csv_path.open('w', newline='', encoding='utf-8') as f:
                writer = csv.DictWriter(f, fieldnames=columns)
                writer.writeheader()
                writer.writerows(rows)
            if marks:
                with Path(str(stem) + '_disturbances.csv').open('w', newline='', encoding='utf-8') as f:
                    writer = csv.writer(f)
                    writer.writerow(['manual_marker_time_s'])
                    writer.writerows([[m] for m in marks])
            status.set_text(f'{len(rows)} frames | {rows[0]["time_source"]} | 115200 baud' if args.baud == 115200 else f'{len(rows)} frames | {rows[0]["time_source"]} | {args.baud} baud')
            fig.savefig(png_path, dpi=180, bbox_inches='tight')
            print(f'Saved {csv_path}\nSaved {png_path}')


if __name__ == "__main__":
    main()
