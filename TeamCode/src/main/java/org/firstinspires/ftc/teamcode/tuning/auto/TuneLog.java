package org.firstinspires.ftc.teamcode.tuning.auto;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;
import java.util.Properties;

/**
 * Salveaza datele testelor automate pe Control Hub, in /sdcard/FIRST/tune:
 *   nume_ora.csv        = toate masuratorile
 *   results.properties  = ultimele valori gasite, citite si de celelalte teste
 */
public class TuneLog {
    // folderul de pe Control Hub; pe laptop il aduci cu: adb pull /sdcard/FIRST/tune
    private static final File FOLDER = new File(AppUtil.FIRST_FOLDER, "tune");
    private static final File RESULTS = new File(FOLDER, "results.properties");

    private final String name;
    // tinem totul in memorie si scriem o singura data, la final, ca sa nu incetinim testul
    private final StringBuilder csv = new StringBuilder();
    // valorile finale gasite de testul curent
    private final Properties found = new Properties();

    /** name = numele testului (ex. "shooter"), header = numele coloanelor din CSV. */
    public TuneLog(String name, String header) {
        this.name = name;
        csv.append(header).append('\n');
    }

    /** Un rand de masuratori: faza testului + valorile. */
    public void row(String phase, double... values) {
        // Locale.US = punct la zecimale, nu virgula, altfel se strica CSV-ul
        csv.append(phase);
        for (double v : values) csv.append(',').append(String.format(Locale.US, "%.5f", v));
        csv.append('\n');
    }

    /** O valoare finala, ex. "P". Se salveaza ca "shooter.P". */
    public void result(String key, double value) {
        found.setProperty(name + "." + key, String.format(Locale.US, "%.6f", value));
        csv.append("# ").append(key).append(',')
                .append(String.format(Locale.US, "%.6f", value)).append('\n');
    }

    /** Intoarce numele fisierului sau motivul pentru care nu s-a salvat. */
    public String save() {
        FOLDER.mkdirs();
        // ora in secunde face ca fiecare rulare sa aiba fisierul ei
        String file = name + "_" + System.currentTimeMillis() / 1000 + ".csv";
        try {
            try (FileWriter w = new FileWriter(new File(FOLDER, file))) {
                w.write(csv.toString());
            }
            if (!found.isEmpty()) {
                // pastram si valorile celorlalte teste, schimbam doar ce am gasit acum
                Properties all = load();
                all.putAll(found);
                try (FileOutputStream out = new FileOutputStream(RESULTS)) {
                    all.store(out, "valori gasite de testele automate");
                }
            }
            return file;
        } catch (IOException e) {
            return "NU s-a salvat: " + e.getMessage();
        }
    }

    /** Citeste o valoare gasita de alt test; fallback = ce intoarce daca nu exista. */
    public static double read(String key, double fallback) {
        try {
            return Double.parseDouble(load().getProperty(key, ""));
        } catch (NumberFormatException e) {
            return fallback;
        }
    }

    private static Properties load() {
        Properties p = new Properties();
        if (RESULTS.exists()) {
            try (FileInputStream in = new FileInputStream(RESULTS)) {
                p.load(in);
            } catch (IOException ignored) {
                // fara fisier folosim valorile implicite
            }
        }
        return p;
    }

    /** Dreapta y = a + b*x prin metoda celor mai mici patrate. Intoarce {a, b, R2}. */
    public static double[] line(double[] x, double[] y, int n) {
        // mediile
        double mx = 0, my = 0;
        for (int i = 0; i < n; i++) {
            mx += x[i] / n;
            my += y[i] / n;
        }
        // cat variaza x, y si cat variaza impreuna
        double sxx = 0, sxy = 0, syy = 0;
        for (int i = 0; i < n; i++) {
            sxx += (x[i] - mx) * (x[i] - mx);
            sxy += (x[i] - mx) * (y[i] - my);
            syy += (y[i] - my) * (y[i] - my);
        }
        // b = panta, a = valoarea la x = 0, R2 aproape de 1 = punctele stau bine pe dreapta
        double b = sxx == 0 ? 0 : sxy / sxx;
        return new double[]{my - b * mx, b, sxx == 0 || syy == 0 ? 0 : sxy * sxy / (sxx * syy)};
    }
}
