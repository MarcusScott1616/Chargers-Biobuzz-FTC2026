package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.hardware.I2cDeviceSynch;
import org.firstinspires.ftc.teamcode.TurretCode.TagClusters;
import org.junit.Test;

import java.lang.reflect.Proxy;

import static org.junit.Assert.*;

public class TagClustersTest {

    private static HuskyLens makeStubHuskyLens() {
        I2cDeviceSynch synch = (I2cDeviceSynch) Proxy.newProxyInstance(
                I2cDeviceSynch.class.getClassLoader(),
                new Class<?>[]{I2cDeviceSynch.class},
                (proxy, method, args) -> {
                    Class<?> ret = method.getReturnType();
                    if (ret == boolean.class) return false;
                    if (ret == byte.class) return (byte) 0;
                    if (ret == short.class) return (short) 0;
                    if (ret == int.class) return 0;
                    if (ret == long.class) return 0L;
                    if (ret == float.class) return 0f;
                    if (ret == double.class) return 0.0;
                    return null;
                }
        );
        return new HuskyLens(synch);
    }

    private static HuskyLens.Block makeBlock(HuskyLens husky, int id, int x, int y, int width, int height) {
        byte[] data = new byte[16];
        writeLeShort(data, 5, x);
        writeLeShort(data, 7, y);
        writeLeShort(data, 9, width);
        writeLeShort(data, 11, height);
        writeLeShort(data, 13, id);
        return husky.new Block(data);
    }

    private static void writeLeShort(byte[] buf, int offset, int val) {
        buf[offset] = (byte) (val & 0xFF);
        buf[offset + 1] = (byte) ((val >> 8) & 0xFF);
    }

    @Test
    public void identifyHandlesNullAndEmptyGracefully() {
        assertNull(TagClusters.identify(null).name);
        assertNull(TagClusters.identify(new HuskyLens.Block[0], "blue", 1).name);
    }

    @Test
    public void identifyFiltersByAllianceAndSpecificHiveNumber() {
        HuskyLens husky = makeStubHuskyLens();
        HuskyLens.Block[] blocks = {
                makeBlock(husky, 1, 160, 120, 40, 40),  // red 2
                makeBlock(husky, 2, 170, 120, 40, 40),  // red 2 (more tags!)
                makeBlock(husky, 13, 120, 120, 40, 40), // red 1
                makeBlock(husky, 5, 100, 120, 40, 40)   // blue 1
        };

        // Any red Hive: red 2 wins (2 tags vs 1 tag)
        TagClusters.Result anyRed = TagClusters.identify(blocks, "red");
        assertEquals("red 2", anyRed.name);
        assertEquals(2, anyRed.tagsFound);

        // Specific Hive 1 on red: must restrict to "red 1" even though "red 2" has 2 tags
        TagClusters.Result redHive1 = TagClusters.identify(blocks, "red", 1);
        assertEquals("red 1", redHive1.name);
        assertEquals(1, redHive1.tagsFound);

        // Specific Blue Hive 2 has no visible tags -> null (do not match blue 1 tag ID 5)
        TagClusters.Result blueHive2 = TagClusters.identify(blocks, "blue", 2);
        assertNull(blueHive2.name);
    }
}
