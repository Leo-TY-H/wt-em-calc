// Writes the program file Ghidra imported, byte for byte. Argument: output path.
import ghidra.app.script.GhidraScript;
import ghidra.program.database.mem.FileBytes;
import java.io.*;
public class ExportOriginal extends GhidraScript {
    public void run() throws Exception {
        FileBytes source = currentProgram.getMemory().getAllFileBytes().get(0);
        byte[] part = new byte[1 << 20];
        try (OutputStream out = new BufferedOutputStream(new FileOutputStream(getScriptArgs()[0]))) {
            for (long at = 0; at < source.getSize();) {
                int n = source.getOriginalBytes(at, part, 0, (int)Math.min(part.length, source.getSize() - at));
                if (n <= 0) throw new IOException("short read at " + at);
                out.write(part, 0, n); at += n;
            }
        }
        println("WT_EXPORTED " + source.getFilename() + " " + source.getSize());
    }
}