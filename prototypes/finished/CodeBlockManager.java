package com.epra.epralib.ftclib.concurrent;

import java.util.Collections;
import java.util.HashMap;
import java.util.Map;

/**
 * Runs named user-defined code blocks independently.
 *
 * <p>Each block runs on its own worker thread. Blocks must call
 * {@link Context#checkpoint()} periodically (or use {@link Context#sleep(long)})
 * for pause and stop requests to take effect promptly. A pause preserves the
 * worker's call stack; stopping ends that run, so a later resume starts the
 * block again from its first instruction.</p>
 *
 * <p>Use this for coordinating independent robot subsystems, not for running
 * multiple commands that write to the same hardware device concurrently.</p>
 */
public final class CodeBlockManager implements AutoCloseable {
    public enum State { DEFINED, RUNNING, PAUSE_REQUESTED, PAUSED, STOPPED, FINISHED, FAILED }

    /** User code for a named block. */
    public interface CodeBlock {
        void run(Context context) throws Exception;
    }

    private final Map<String, BlockEntry> blocks = new HashMap<>();
    private volatile boolean closed;

    /** Define or replace a block. A block without loop enabled executes once. */
    public synchronized void define(String name, boolean loop, CodeBlock code) {
        ensureOpen();
        validateName(name);
        if (code == null) throw new IllegalArgumentException("Code block cannot be null.");
        BlockEntry existing = blocks.get(name);
        if (existing != null && isActive(existing.state)) {
            throw new IllegalStateException("Cannot redefine a running or paused block: " + name);
        }
        blocks.put(name, new BlockEntry(name, loop, code));
    }

    /** Start a block from its first instruction. Starting an active block is a no-op. */
    public void start(String name) {
        BlockEntry entry;
        synchronized (this) {
            ensureOpen();
            entry = require(name);
            if (isActive(entry.state)) return;
            launch(entry);
        }
    }

    /** Request a pause. The block pauses at its next checkpoint. */
    public void pause(String name) {
        synchronized (this) {
            ensureOpen();
            BlockEntry entry = require(name);
            if (entry.state == State.RUNNING) entry.state = State.PAUSE_REQUESTED;
        }
    }

    /** Stop a block and reset its next run to the beginning. */
    public void stop(String name) {
        synchronized (this) {
            ensureOpen();
            BlockEntry entry = require(name);
            if (entry.state == State.RUNNING || entry.state == State.PAUSE_REQUESTED || entry.state == State.PAUSED) {
                entry.generation++;
                entry.state = State.STOPPED;
                synchronized (entry.monitor) { entry.monitor.notifyAll(); }
                if (entry.worker != null) entry.worker.interrupt();
            } else if (entry.state == State.FINISHED || entry.state == State.FAILED || entry.state == State.DEFINED) {
                entry.state = State.STOPPED;
            }
        }
    }

    /** Resume a paused block in place; a stopped/finished block starts at the top. */
    public void resume(String name) {
        synchronized (this) {
            ensureOpen();
            BlockEntry entry = require(name);
            if (entry.state == State.PAUSED || entry.state == State.PAUSE_REQUESTED) {
                entry.state = State.RUNNING;
                synchronized (entry.monitor) { entry.monitor.notifyAll(); }
            } else if (entry.state == State.STOPPED || entry.state == State.FINISHED || entry.state == State.FAILED || entry.state == State.DEFINED) {
                launch(entry);
            }
        }
    }

    public synchronized State getState(String name) { return require(name).state; }

    /** Returns the most recent uncaught failure, or null if there was none. */
    public synchronized Throwable getFailure(String name) { return require(name).failure; }

    /** Snapshot of all defined block states. */
    public synchronized Map<String, State> getStates() {
        Map<String, State> result = new HashMap<>();
        for (Map.Entry<String, BlockEntry> item : blocks.entrySet()) result.put(item.getKey(), item.getValue().state);
        return Collections.unmodifiableMap(result);
    }

    private void launch(final BlockEntry entry) {
        entry.generation++;
        final long runGeneration = entry.generation;
        entry.failure = null;
        entry.state = State.RUNNING;
        Thread worker = new Thread(new Runnable() {
            @Override public void run() {
                Context context = new Context(CodeBlockManager.this, entry, runGeneration);
                try {
                    do {
                        context.checkpoint();
                        entry.code.run(context);
                        context.checkpoint();
                    } while (entry.loop && !context.isStopped());
                    synchronized (CodeBlockManager.this) {
                        if (entry.generation == runGeneration && entry.state != State.STOPPED) entry.state = State.FINISHED;
                    }
                } catch (InterruptedException interrupted) {
                    Thread.currentThread().interrupt();
                    synchronized (CodeBlockManager.this) {
                        if (entry.generation == runGeneration && entry.state != State.STOPPED) {
                            entry.failure = interrupted;
                            entry.state = State.FAILED;
                        }
                    }
                } catch (Throwable failure) {
                    synchronized (CodeBlockManager.this) {
                        if (entry.generation == runGeneration) {
                            entry.failure = failure;
                            entry.state = State.FAILED;
                        }
                    }
                }
            }
        }, "EPRALib-CodeBlock-" + entry.name);
        worker.setDaemon(true);
        entry.worker = worker;
        worker.start();
    }

    private boolean isStopped(BlockEntry entry, long generation) {
        return closed || entry.generation != generation || entry.state == State.STOPPED;
    }

    private void checkpoint(BlockEntry entry, long generation) throws InterruptedException {
        synchronized (entry.monitor) {
            while (true) {
                if (closed || entry.generation != generation || entry.state == State.STOPPED) {
                    throw new InterruptedException("Code block stopped");
                }
                if (entry.state != State.PAUSE_REQUESTED && entry.state != State.PAUSED) return;
                entry.state = State.PAUSED;
                entry.monitor.wait();
            }
        }
    }

    private synchronized BlockEntry require(String name) {
        validateName(name);
        BlockEntry entry = blocks.get(name);
        if (entry == null) throw new IllegalArgumentException("No code block named: " + name);
        return entry;
    }

    private static boolean isActive(State state) {
        return state == State.RUNNING || state == State.PAUSE_REQUESTED || state == State.PAUSED;
    }

    private static void validateName(String name) {
        if (name == null || name.trim().isEmpty()) throw new IllegalArgumentException("Code block name cannot be empty.");
    }

    private void ensureOpen() { if (closed) throw new IllegalStateException("CodeBlockManager is closed."); }

    /** Stop all blocks and prevent any new blocks from being started. */
    @Override public void close() {
        synchronized (this) {
            if (closed) return;
            closed = true;
            for (BlockEntry entry : blocks.values()) {
                entry.generation++;
                entry.state = State.STOPPED;
                synchronized (entry.monitor) { entry.monitor.notifyAll(); }
                if (entry.worker != null) entry.worker.interrupt();
            }
        }
    }

    private static final class BlockEntry {
        final String name;
        final boolean loop;
        final CodeBlock code;
        final Object monitor = new Object();
        volatile State state = State.DEFINED;
        volatile long generation;
        volatile Thread worker;
        volatile Throwable failure;
        BlockEntry(String name, boolean loop, CodeBlock code) { this.name = name; this.loop = loop; this.code = code; }
    }

    /** Utilities available inside a running block. */
    public static final class Context {
        private final CodeBlockManager manager;
        private final BlockEntry entry;
        private final long generation;
        private Context(CodeBlockManager manager, BlockEntry entry, long generation) {
            this.manager = manager; this.entry = entry; this.generation = generation;
        }
        /** Call between operations so pause/stop requests are handled promptly. */
        public void checkpoint() throws InterruptedException { manager.checkpoint(entry, generation); }
        /** Sleep in short intervals so pause and stop remain responsive. */
        public void sleep(long milliseconds) throws InterruptedException {
            if (milliseconds < 0) throw new IllegalArgumentException("Sleep duration cannot be negative.");
            long end = System.currentTimeMillis() + milliseconds;
            do {
                checkpoint();
                long remaining = end - System.currentTimeMillis();
                if (remaining <= 0) break;
                Thread.sleep(Math.min(remaining, 20L));
            } while (true);
            checkpoint();
        }
        public boolean isStopped() { return manager.isStopped(entry, generation); }
        public String getName() { return entry.name; }
    }
}
