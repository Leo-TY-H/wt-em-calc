// Export selected current-binary functions from a transient read-only import.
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
import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import java.util.Base64;

public class ExportMechanics extends GhidraScript {
    private String hex(byte[] bytes) {
        StringBuilder out = new StringBuilder();
        for (byte b : bytes) out.append(String.format("%02x", b & 255));
        return out.toString();
    }
    @Override public void run() throws Exception {
        String[] args = getScriptArgs();
        if (args.length < 2 || args.length > 17) throw new IllegalArgumentException("Expected binary hash and 1..16 address ranges");
        String actual = currentProgram.getExecutableSHA256();
        if (!args[0].equalsIgnoreCase(actual)) throw new IllegalStateException("Imported binary hash differs: " + actual);
        if (currentProgram.getImageBase().getOffset() != 0x140000000L) throw new IllegalStateException("Unexpected image base");
        System.out.println("WT_PROGRAM " + actual + " " + currentProgram.getName());
        DecompInterface decompiler = new DecompInterface();
        decompiler.toggleCCode(true);
        decompiler.toggleSyntaxTree(false);
        if (!decompiler.openProgram(currentProgram)) throw new IllegalStateException(decompiler.getLastMessage());
        int total = 0;
        int functionCeiling = Integer.getInteger("wt.mechanics.function.ceiling", 400000);
        if (functionCeiling < 1 || functionCeiling > 800000) throw new IllegalArgumentException("Function output ceiling");
        int timeout = Integer.getInteger("wt.mechanics.timeout", 180);
        if (timeout < 1 || timeout > 600) throw new IllegalArgumentException("Decompile timeout ceiling");
        int transaction = currentProgram.startTransaction("temporary mechanics recovery");
        try {
            for (int i = 1; i < args.length; ++i) {
                String[] parts = args[i].split(":");
                if (parts.length != 2) throw new IllegalArgumentException("Address range");
                Address start = toAddr(parts[0]), end = toAddr(parts[1]);
                int length = (int) end.subtract(start);
                if (length <= 0 || length > 131072) throw new IllegalArgumentException("Function byte ceiling");
                byte[] source = new byte[length];
                currentProgram.getMemory().getBytes(start, source);
                String digest = hex(MessageDigest.getInstance("SHA-256").digest(source));
                System.out.println("WT_BEGIN " + start + " " + end + " " + digest);
                AddressSet body = new AddressSet(start, end.subtract(1));
                Address cursor = start;
                while (cursor.compareTo(end) < 0) {
                    monitor.checkCancelled();
                    Instruction instruction = getInstructionAt(cursor);
                    if (instruction == null) {
                        DisassembleCommand command = new DisassembleCommand(cursor, body, false);
                        if (!command.applyTo(currentProgram, monitor)) throw new IllegalStateException("Disassembly failed at " + cursor);
                        instruction = getInstructionAt(cursor);
                    }
                    if (instruction == null) throw new IllegalStateException("No instruction at " + cursor);
                    cursor = cursor.add(instruction.getLength());
                }
                Function function = getFunctionAt(start);
                if (function == null) function = currentProgram.getFunctionManager().createFunction("FUN_" + start, start, body, SourceType.ANALYSIS);
                else function.setBody(body);
                DecompileResults result = decompiler.decompileFunction(function, timeout, monitor);
                if (!result.decompileCompleted() || result.getDecompiledFunction() == null) {
                    System.out.println("WT_FAILED " + start + " " + result.getErrorMessage().replace('\n',' ').replace('\r',' '));
                    continue; // No acceptance for this function; retain independent later exports.
                }
                byte[] code = result.getDecompiledFunction().getC().getBytes(StandardCharsets.UTF_8);
                if (code.length > functionCeiling || total + code.length > 1000000) {
                    System.out.println("WT_FAILED " + start + " bounded decompile export ceiling, bytes=" + code.length);
                    continue;
                }
                total += code.length;
                System.out.println("WT_CODE " + start + " " + end + " " + digest + " " + Base64.getEncoder().encodeToString(code));
                System.out.println("WT_DONE " + start + " " + code.length);
            }
        } finally { decompiler.dispose(); currentProgram.endTransaction(transaction, false); }
    }
}
