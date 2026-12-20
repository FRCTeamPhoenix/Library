Taken from [Recording Inputs/Annotation Logging](https://docs.advantagekit.org/data-flow/recording-inputs/annotation-logging) and [Recording Outputs/Annotation Logging](https://docs.advantagekit.org/data-flow/recording-outputs/annotation-logging)

# Annotating Inputs

By adding the `@AutoLog` annotation to your inputs class, AdvantageKit will automatically generate implementations of `toLog` and `fromLog` for your inputs. All data types are supported with the exception of mechanism states. Loggable inputs can also be nested and used as fields.

For example:

```java
@AutoLog
public class MyInputs {
    public double myNumber = 0.0;
    public Pose2d myPose = new Pose2d();
    public MyEnum myEnum = MyEnum.VALUE;
}
```

This will generate the following class:

```java
class MyInputsAutoLogged extends MyInputs implements LoggableInputs {
    public void toLog(LogTable table) {
        table.put("MyNumber", myField);
        table.put("MyPose", myPose);
        table.put("MyEnum", myEnum);
    }

    public void fromLog(LogTable table) {
        myNumber = table.get("MyNumber", myNumber);
        myPose = table.get("MyPose", myPose);
        myEnum = table.get("MyEnum", myEnum);
    }
}
```

Note that you should use the `<className>AutoLogged` class, rather than your annotated class. The AdvantageKit template projects are a useful reference for how to use `@AutoLog` in a full project.

# Annotating Outputs

The `@AutoLogOutput` annotation can also be used to automatically log the value of a field or getter method as an output periodically (including private fields and methods). The key will be selected automatically, or it can be overridden using the `key` parameter. All data types are supported, including arrays and structured data types.

```java
public class Example {
    @AutoLogOutput // Logged as "Example/MyPose"
    private Pose2d myPose = new Pose2d();

    @AutoLogOutput(key = "Custom/Speeds")
    public double[] getSpeeds() {...}
}
```
