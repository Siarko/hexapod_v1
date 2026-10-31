package pl.siarko.cli.memtest;

/** A memory test step that could not be done (the robot didn't answer, a screen not found, the Wi-Fi not up...) */
class MemTestException extends Exception {
    MemTestException(String message) {
        super(message);
    }

    MemTestException(String message, Throwable cause) {
        super(message, cause);
    }
}
