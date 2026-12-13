// Decompile selected functions of the pinned executable into plain C files.
// Arguments: <binary sha256> <output directory> <start:end>...
// Research evidence only; the original instructions remain the authority.
// @category Reconstruction
import ghidra.app.script.GhidraScript;
import ghidra.app.cmd.disassemble.DisassembleCommand;
import ghidra.app.decompiler.DecompInterface;
import ghidra.app.decompiler.DecompileResults;
import ghidra.program.model.address.Address;
import ghidra.program.model.address.AddressSet;
import ghidra.program.model.listing.Function;
import ghidra.program.model.listing.Instruction;
import ghidra.program.model.symbol.SourceType;
import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;

public class DecompFunctions extends GhidraScript {
    @Override public void run() throws Exception {
        String[] args = getScriptArgs();
        if (args.length < 3) throw new IllegalArgumentException("Expected hash, output directory and address ranges");
        String actual = currentProgram.getExecutableSHA256();
        if (!args[0].equalsIgnoreCase(actual)) throw new IllegalStateException("Imported binary hash differs: " + actual);
        File out = new File(args[1]);
        out.mkdirs();
        DecompInterface decompiler = new DecompInterface();
        decompiler.toggleCCode(true);
        decompiler.toggleSyntaxTree(false);
        if (!decompiler.openProgram(currentProgram)) throw new IllegalStateException(decompiler.getLastMessage());
        int timeout = Integer.getInteger("wt.mechanics.timeout", 300);
        try {
            for (int i = 2; i < args.length; ++i) {
                String[] parts = args[i].split(":");
                Address start = toAddr(parts[0]), end = toAddr(parts[1]);
                AddressSet body = new AddressSet(start, end.subtract(1));
                Address cursor = start;
                boolean ok = true;
                while (cursor.compareTo(end) < 0) {
                    Instruction instruction = getInstructionAt(cursor);
                    if (instruction == null) {
                        DisassembleCommand command = new DisassembleCommand(cursor, body, false);
                        command.applyTo(currentProgram, monitor);
                        instruction = getInstructionAt(cursor);
                    }
                    if (instruction == null) { cursor = cursor.add(1); continue; }
                    cursor = cursor.add(instruction.getLength());
                }
                Function function = getFunctionAt(start);
                try {
                    if (function == null) function = currentProgram.getFunctionManager().createFunction("FUN_" + start, start, body, SourceType.ANALYSIS);
                } catch (Exception e) {
                    function = getFunctionAt(start);
                    if (function == null) function = createFunction(start, "FUN_" + start);
                }
                if (function == null) { println("WT_FAILED " + start + " no function"); continue; }
                DecompileResults result = decompiler.decompileFunction(function, timeout, monitor);
                if (!result.decompileCompleted() || result.getDecompiledFunction() == null) {
                    println("WT_FAILED " + start + " " + result.getErrorMessage());
                    continue;
                }
                byte[] code = result.getDecompiledFunction().getC().getBytes(StandardCharsets.UTF_8);
                Files.write(new File(out, start.toString() + ".c").toPath(), code);
                println("WT_DONE " + start + " " + code.length);
            }
        } finally { decompiler.dispose(); }
    }
}
