CodeBlocks added based off of javascript functions.
Heres how to use them:

Import CodeBlocks.
`import com.epra.epralib.ftclib.concurrent.CodeBlockManager;`

Creating your first CodeBlock
First, create a manager:


`CodeBlockManager blocks = new CodeBlockManager();`



Now define a block:
``` groovy
blocks.define("shoot", false, context -> {

    shooter.setPower(1.0);

    context.sleep(2000);

    shooter.setPower(0);

});
```


Here's what each part means:
- "shoot" is the block's name.
- false means it runs once.
- context provides functions for controlling execution.
- Everything inside { } is the block's code.
Defining a block does not start it.

To start it:
`blocks.start("shoot");`


4. Creating a looping CodeBlock
For example, an intake that runs continuously:
``` groovy

blocks.define("intake", true, context -> {

    intake.setPower(1.0);

    context.sleep(100);

});
```


The true enables looping.

When the code reaches the end, it starts again from the beginning.

Start it with:
`blocks.start("intake");`


5. Running multiple blocks simultaneously
This is where CodeBlocks become especially useful.
`blocks.start("shoot");`
`blocks.start("intake");`
`blocks.start("drivetrain");`


All three blocks can run independently.

You don't need to wait for one to finish before starting another.
6. Pausing, stopping, and resuming
You can control individual blocks at any time.

Pause:
`blocks.pause("intake");`


The block pauses at its next checkpoint and preserves its execution position.

Resume:
`blocks.resume("intake");`


It continues from where it paused.

Stop:
`blocks.stop("shoot");`


This stops the block and resets its next execution to the beginning.

Restart:
`blocks.resume("shoot");`


A stopped block starts from the beginning when resumed.
7. Using checkpoints
This is particularly important.

A block needs to periodically check whether it has been paused or stopped.

The easiest way is to use:
`context.sleep(100);`


You can also use:
`context.checkpoint();`


For example:
``` groovy
blocks.define("example", true, context -> {

    motor1.setPower(1);

    context.checkpoint();

    motor2.setPower(1);

    context.sleep(500);

    motor1.setPower(0);
    motor2.setPower(0);

});
```


Without checkpoints, a block executing a long operation might not respond promptly to pause or stop requests.
8. Complete FTC example
Here is an example of how you could put everything together in a LinearOpMode.
``` groovy
@Autonomous(name = "CodeBlock Example")
public class CodeBlockExample extends LinearOpMode {

    private DcMotor shooter;
    private DcMotor intake;

    @Override
    public void runOpMode() throws InterruptedException {

        shooter = hardwareMap.get(DcMotor.class, "shooter");
        intake = hardwareMap.get(DcMotor.class, "intake");

        CodeBlockManager blocks = new CodeBlockManager();

        // Define shooter block
        blocks.define("shoot", false, context -> {

            shooter.setPower(1.0);

            context.sleep(2000);

            shooter.setPower(0);

        });

        // Define intake block
        blocks.define("intake", true, context -> {

            intake.setPower(1.0);

            context.sleep(100);

        });

        telemetry.addLine("Ready!");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            blocks.close();
            return;
        }

        try {

            // Start both blocks
            blocks.start("shoot");
            blocks.start("intake");

            sleep(3000);

            // Pause intake
            blocks.pause("intake");

            sleep(1000);

            // Resume intake
            blocks.resume("intake");

            sleep(2000);

            // Stop intake
            blocks.stop("intake");

        } finally {

            // Shut down all blocks
            blocks.close();

            shooter.setPower(0);
            intake.setPower(0);

        }
    }
}
```


9. Checking a block's status
You can check what a block is doing:
``` groovy
CodeBlockManager.State state =
    blocks.getState("shoot");
```


Possible states and their meanings:
`DEFINED`	Created, not started


`RUNNING`	Currently running


`PAUSE_REQUESTED`	Waiting for a checkpoint to pause


`PAUSED`	Paused

`STOPPED`	Stopped and reset


`FINISHED`	Completed

`FAILED`	Encountered an error


You can also get all block states:
``` groovy

telemetry.addData("Blocks", blocks.getStates());
telemetry.update();
```


10. Important things to remember
- Don't have two blocks controlling the same motor at the same time. That can cause conflicting motor commands.
- Always call `blocks.close()` when your OpMode ends.
- Use `context.sleep()` instead of ordinary `Thread.sleep()` inside blocks so pause and stop requests can be handled.
- A pause only takes effect when the block reaches a checkpoint.
- A stop resets execution, but it does not automatically undo hardware commands. Explicitly set motors to zero when appropriate

11. How to add to library
You must put codeblocks in this specific folder for full functionality, for example, for EPRAlib, it would be stored here:
``` groovy
ftclib/
└── src/
    └── main/
        └── java/
            └── com/
                └── epra/
                    └── epralib/
                        └── ftclib/
                            └── concurrent/
                                └── CodeBlockManager.java
```
