package UsefullClasses;

import java.io.BufferedWriter;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;

public class CsvLogger {

    private BufferedWriter writer = null;
    private int flushCounter = 0;

    /** Initialize CSV logger with header */
    public void init(String fileName, String header) {
        try {
            writer = new BufferedWriter(new FileWriter(fileName, false)); // false = overwrite each run
            writer.write(header + "\n");
            writer.flush();
        } catch (IOException e) {
            writer = null;
            e.printStackTrace();
        }
    }

    /** Write one CSV row */
    public void write(double... vals) {
        if (writer == null) return;

        try {
            StringBuilder sb = new StringBuilder();

            for (int i = 0; i < vals.length; i++) {
                sb.append(String.format(Locale.US, "%.4f", vals[i]));
                if (i < vals.length - 1) sb.append(",");
            }
            sb.append("\n");

            writer.write(sb.toString());

            // periodic flush
            if (++flushCounter % 100 == 0) {
                writer.flush();
            }

        } catch (IOException e) {
            e.printStackTrace();
        }
    }

    /** Close file safely */
    public void close() {
        if (writer != null) {
            try {
                writer.flush();
                writer.close();
            } catch (IOException e) {
                e.printStackTrace();
            }
        }
    }
}
