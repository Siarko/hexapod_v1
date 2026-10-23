package pl.siarko.cli;

/** A command failed: the message for the user and the exit code (1 refused / failed, 2 no connection) */
public class CliException extends Exception {

    private final int exitCode;

    public CliException(int exitCode, String message) {
        super(message);
        this.exitCode = exitCode;
    }

    public int getExitCode() {
        return exitCode;
    }
}
