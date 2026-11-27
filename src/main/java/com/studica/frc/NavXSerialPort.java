package com.studica.frc;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.util.Arrays;
import java.util.concurrent.TimeUnit;

/**
 * Minimal Linux serial port used by {@link SerialIO}.
 *
 * <p>WPILib 2027's {@code SerialPort} is not implemented on SystemCore yet (every call returns a
 * handle error), so the navX USB link talks to the tty device directly. The navX enumerates as a
 * USB CDC-ACM device (normally {@code /dev/ttyACM0}); baud rate is irrelevant for CDC-ACM, but the
 * tty must be in raw mode so the kernel does not translate or swallow bytes. Raw mode is set with
 * {@code stty}.
 *
 * <p>Only the subset of the old WPILib SerialPort API that SerialIO uses is implemented, with the
 * same semantics: methods throw RuntimeException on I/O failure, which SerialIO already handles by
 * resetting the port.
 */
class NavXSerialPort implements AutoCloseable {
  private final String m_path;
  private final FileInputStream m_in;
  private final FileOutputStream m_out;
  private double m_timeoutSeconds = 5.0;
  private boolean m_terminationEnabled = false;
  private byte m_terminator = '\n';

  NavXSerialPort(int baudRate, String devicePath) {
    m_path = devicePath;
    File dev = new File(devicePath);
    if (!dev.exists()) {
      throw new RuntimeException("navX serial device " + devicePath + " does not exist");
    }
    configureRaw(devicePath, baudRate);
    try {
      m_in = new FileInputStream(dev);
      m_out = new FileOutputStream(dev);
    } catch (IOException ex) {
      throw new RuntimeException("Unable to open navX serial device " + devicePath, ex);
    }
  }

  private static void configureRaw(String path, int baudRate) {
    try {
      Process p =
          new ProcessBuilder(
                  "stty", "-F", path, Integer.toString(baudRate), "raw", "-echo", "-echoe",
                  "-echok", "-echoctl", "-echoke", "-ixon", "-ixoff", "-crtscts", "clocal",
                  "cread", "min", "0", "time", "0")
              .redirectErrorStream(true)
              .start();
      if (!p.waitFor(2, TimeUnit.SECONDS)) {
        p.destroyForcibly();
        System.out.println("navX-Sensor: stty timed out configuring " + path);
      } else if (p.exitValue() != 0) {
        String out = new String(p.getInputStream().readAllBytes());
        System.out.println("navX-Sensor: stty failed for " + path + ": " + out.trim());
      }
    } catch (IOException | InterruptedException ex) {
      System.out.println("navX-Sensor: unable to run stty for " + path + ": " + ex);
    }
  }

  void setReadBufferSize(int size) {
    // Kernel tty buffering is used; nothing to configure.
  }

  void setTimeout(double timeoutSeconds) {
    m_timeoutSeconds = timeoutSeconds;
  }

  void enableTermination(char terminator) {
    m_terminationEnabled = true;
    m_terminator = (byte) terminator;
  }

  void disableTermination() {
    m_terminationEnabled = false;
  }

  int getBytesReceived() {
    try {
      return m_in.available();
    } catch (IOException ex) {
      throw new RuntimeException("navX serial read error on " + m_path, ex);
    }
  }

  /**
   * Reads up to {@code count} bytes. Like WPILib's SerialPort, this blocks until {@code count}
   * bytes arrive, the termination character is received (if enabled), or the timeout expires.
   */
  byte[] read(int count) {
    byte[] buf = new byte[count];
    int n = 0;
    long deadline = System.nanoTime() + (long) (m_timeoutSeconds * 1e9);
    try {
      while (n < count) {
        int avail = m_in.available();
        if (avail > 0) {
          int got = m_in.read(buf, n, Math.min(avail, count - n));
          if (got < 0) {
            throw new RuntimeException("navX serial device " + m_path + " closed");
          }
          if (m_terminationEnabled) {
            for (int i = n; i < n + got; i++) {
              if (buf[i] == m_terminator) {
                n += got;
                return Arrays.copyOf(buf, n);
              }
            }
          }
          n += got;
        } else {
          if (System.nanoTime() >= deadline) {
            break;
          }
          Thread.sleep(1);
        }
      }
    } catch (IOException ex) {
      throw new RuntimeException("navX serial read error on " + m_path, ex);
    } catch (InterruptedException ex) {
      Thread.currentThread().interrupt();
    }
    return Arrays.copyOf(buf, n);
  }

  int write(byte[] buffer, int count) {
    try {
      m_out.write(buffer, 0, count);
      return count;
    } catch (IOException ex) {
      throw new RuntimeException("navX serial write error on " + m_path, ex);
    }
  }

  void flush() {
    try {
      m_out.flush();
    } catch (IOException ex) {
      throw new RuntimeException("navX serial flush error on " + m_path, ex);
    }
  }

  /** Discards any buffered received data. */
  void reset() {
    try {
      int avail;
      byte[] scratch = new byte[256];
      while ((avail = m_in.available()) > 0) {
        if (m_in.read(scratch, 0, Math.min(avail, scratch.length)) < 0) {
          break;
        }
      }
    } catch (IOException ex) {
      throw new RuntimeException("navX serial reset error on " + m_path, ex);
    }
  }

  @Override
  public void close() {
    try {
      m_in.close();
    } catch (IOException ignored) {
      // closing anyway
    }
    try {
      m_out.close();
    } catch (IOException ignored) {
      // closing anyway
    }
  }
}
