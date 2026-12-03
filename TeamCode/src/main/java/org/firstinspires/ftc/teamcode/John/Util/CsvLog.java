package org.firstinspires.ftc.teamcode.John.Util;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.math.BigDecimal;
import java.math.RoundingMode;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;
import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.TimeUnit;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Small CSV logger for reviewing runs offline. Writes to
 * /sdcard/FIRST/john_v3_logs/r<run>_<name>_<time>.csv on the Control Hub; copy with:
 *   adb pull /sdcard/FIRST/john_v3_logs
 *
 * John v2 (the rebuild for the second competition, 2026-11) logs to its own folder, FOLDER, with run
 * numbers from FIRST_RUN, so its logs never mix with v1's (/sdcard/FIRST/john_logs, r0001-r0288):
 * the shooter, intakes and wiring changed, and v1 data (e.g. Shot Calibration coverage) does not
 * apply.
 *
 * John v3 (2026-11-28: new, lighter flywheel; a gravity indexer may follow) logs to john_v3_logs from
 * r3001, so its flywheel and shot stats never mix with v2's (/sdcard/FIRST/john_v2_logs, r1001-r1222).
 * The first v3 runs, all of 2026-11-28 (r1223-r1247), were logged in the v2 folder before this change;
 * they are archived with v3 on the PC (C:\ftc\john_v3_logs\2026-11-28).
 *
 * The Control Hub has no battery-backed clock: its time restarts at 1969-12-31 on every boot, so
 * times repeat across boots. The run number does not: it is one more than the highest run number
 * already in the folder, so sorting the file names puts the runs in order and the last is the latest.
 *
 * Logging never throws: if the file cannot be written, the OpMode keeps running and error() says why.
 *
 * Speed (2026-12-03): the loop only builds the line; a background thread writes it to the file and
 * flushes (every FLUSH_EVERY_ROWS rows, and whenever it has nothing to write for IDLE_FLUSH_MS), so a
 * flush to flash never stalls the loop. Every row is kept, in order; close() writes what is left. Numbers
 * are formatted by hand (same text as String.format "%.3f" / "%.5f"): String.format took ~1-1.5 ms of
 * each 16-28 ms TeleOp loop (loop profiler, "log" part, 2026-12-02).
 */
public class CsvLog {

    /** This robot version's log folder under /sdcard/FIRST. */
    public static final String FOLDER = "john_v3_logs";
    /** Its first run number (v1 ran r0001-r0288, v2 r1001-r1222). */
    public static final int FIRST_RUN = 3001;

    private static final int FLUSH_EVERY_ROWS = 25;
    private static final long IDLE_FLUSH_MS = 200;
    private static final long CLOSE_WAIT_MS = 2000;
    /** Queue markers (compared by identity). */
    private static final String FLUSH = new String("<flush>");
    private static final String CLOSE = new String("<close>");
    private static final Pattern RUN_NUMBER = Pattern.compile("^r(\\d+)_");

    private BufferedWriter writer;
    private String fileName = "";
    private volatile String error = "";
    private final LinkedBlockingQueue<String> queue = new LinkedBlockingQueue<>();
    private Thread thread;
    private volatile boolean open;

    public CsvLog(String name, String header) {
        this(name, header, nextRunNumber());
    }

    /** With a given run number, so several logs of one run share it (see nextRunNumber()). */
    public CsvLog(String name, String header, int run) {
        try {
            File dir = logDir();
            if (!dir.exists() && !dir.mkdirs()) {
                throw new IOException("cannot create " + dir);
            }
            String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
            fileName = String.format(Locale.US, "r%04d_%s_%s.csv", run, name, stamp);
            writer = new BufferedWriter(new FileWriter(new File(dir, fileName)));
            writer.write(header);
            writer.newLine();
            open = true;
            thread = new Thread(this::writeLoop, "CsvLog " + fileName);
            thread.setDaemon(true);
            thread.start();
        } catch (IOException e) {
            writer = null;
            error = e.getMessage();
        }
    }

    /** The background writer: lines in order, flushed every FLUSH_EVERY_ROWS rows and when idle. */
    private void writeLoop() {
        int unflushed = 0;
        try {
            while (true) {
                String line = queue.poll(IDLE_FLUSH_MS, TimeUnit.MILLISECONDS);
                if (line == null || line == FLUSH) {
                    if (unflushed > 0) {
                        writer.flush();
                        unflushed = 0;
                    }
                    continue;
                }
                if (line == CLOSE) {
                    break;
                }
                writer.write(line);
                writer.newLine();
                if (++unflushed >= FLUSH_EVERY_ROWS) {
                    writer.flush();
                    unflushed = 0;
                }
            }
        } catch (IOException e) {
            error = e.getMessage();
            open = false;
            queue.clear();
        } catch (InterruptedException e) {
            // close() timed out: write nothing more
        } finally {
            try {
                writer.close();
            } catch (IOException e) {
                if (error.isEmpty()) error = e.getMessage();
            }
        }
    }

    /** The log folder of this robot version. */
    public static File logDir() {
        return new File(AppUtil.FIRST_FOLDER, FOLDER);
    }

    /** One more than the highest run number among the files already in the log folder (FIRST_RUN if none). */
    public static int nextRunNumber() {
        File dir = logDir();
        int max = 0;
        String[] names = dir.list();
        if (names != null) {
            for (String n : names) {
                Matcher m = RUN_NUMBER.matcher(n);
                if (m.find()) {
                    try {
                        max = Math.max(max, Integer.parseInt(m.group(1)));
                    } catch (NumberFormatException ignored) {
                    }
                }
            }
        }
        return Math.max(FIRST_RUN, max + 1);
    }

    /** Writes one row; values are joined with commas (numbers use '.' decimals). */
    public void row(Object... values) {
        if (!open) {
            return;
        }
        StringBuilder line = new StringBuilder(16 * values.length);
        for (int i = 0; i < values.length; i++) {
            if (i > 0) line.append(',');
            Object v = values[i];
            if (v instanceof Double) {
                // 3 decimals, but small values (gains, coefficients) keep 5 so they are not rounded away
                double d = (Double) v;
                appendFixed(line, d, d != 0 && Math.abs(d) < 0.1 ? 5 : 3);
            } else if (v != null) {
                // Keep the CSV simple: no commas or newlines inside a value
                line.append(v.toString().replace(',', ';').replace('\n', ' '));
            }
        }
        queue.add(line.toString());
    }

    private static final double[] POW10 = {1, 10, 100, 1e3, 1e4, 1e5};

    /**
     * Appends d with the given decimals, exactly as String.format(Locale.US, "%.Nf", d) would (half-up
     * rounding of the double's shortest decimal digits; NaN, Infinity, "-0.000" included). The fast path is plain
     * arithmetic; values that are too large or lie within a hair of a rounding tie go through BigDecimal.
     */
    static void appendFixed(StringBuilder sb, double d, int decimals) {
        if (Double.isNaN(d)) {
            sb.append("NaN");
            return;
        }
        if (Double.isInfinite(d)) {
            sb.append(d > 0 ? "Infinity" : "-Infinity");
            return;
        }
        boolean negative = d < 0 || (d == 0 && 1 / d < 0);
        double a = Math.abs(d);
        double scaled = a * POW10[decimals];
        long units;
        double frac = scaled - Math.floor(scaled);
        if (scaled < 1e15 && Math.abs(frac - 0.5) > 1e-6) {
            units = (long) Math.floor(scaled + 0.5);
        } else {
            // Formatter rounds the double's shortest decimal digits (Double.toString), half up
            BigDecimal bd = new BigDecimal(Double.toString(a)).setScale(decimals, RoundingMode.HALF_UP);
            if (bd.precision() > 17) {
                sb.append(String.format(Locale.US, "%." + decimals + "f", d));
                return;
            }
            units = bd.unscaledValue().longValue();
        }
        if (negative) sb.append('-');
        long pow = (long) POW10[decimals];
        sb.append(units / pow);
        if (decimals > 0) {
            sb.append('.');
            String f = Long.toString(units % pow);
            for (int i = f.length(); i < decimals; i++) sb.append('0');
            sb.append(f);
        }
    }

    /** Writes the buffered rows to storage now (for logs that must survive the app being killed). */
    public void flush() {
        if (open) {
            queue.add(FLUSH);
        }
    }

    /** Writes every row still queued, then closes the file (waits up to CLOSE_WAIT_MS). */
    public void close() {
        if (!open) {
            return;
        }
        open = false;
        queue.add(CLOSE);
        try {
            thread.join(CLOSE_WAIT_MS);
            if (thread.isAlive()) {
                thread.interrupt();
                error = "log not finished after " + CLOSE_WAIT_MS + " ms";
            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    public String fileName() {
        return fileName;
    }

    public String error() {
        return error;
    }
}
