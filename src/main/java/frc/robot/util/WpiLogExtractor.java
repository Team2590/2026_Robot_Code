package frc.robot.util;

import com.fasterxml.jackson.databind.ObjectMapper;
import com.fasterxml.jackson.databind.node.ArrayNode;
import com.fasterxml.jackson.databind.node.ObjectNode;
import edu.wpi.first.util.datalog.DataLogReader;
import edu.wpi.first.util.datalog.DataLogRecord;

import java.io.File;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

public class WpiLogExtractor {

    private static final double DT_SECONDS = 0.02;

    public static void main(String[] args) throws IOException {
        String logPath = args.length > 0 ? args[0] : "logs/akit_26-04-16_15-46-23_mrcmp_q5.wpilog";
        String outPath = "src/main/deploy/turret_replay.json";

        File logFile = new File(logPath);
        if (!logFile.exists()) {
            System.err.println("Log file not found: " + logPath);
            System.exit(1);
        }

        System.out.println("Reading " + logPath + "...");
        DataLogReader reader = new DataLogReader(logPath);

        Map<Integer, String> entryNames = new HashMap<>();
        Map<Integer, String> entryTypes = new HashMap<>();
        List<Double> positionsDeg = new ArrayList<>();

        try {
            for (DataLogRecord record : reader) {
                if (record.isStart()) {
                    try {
                        DataLogRecord.StartRecordData startData = record.getStartData();
                        entryNames.put(startData.entry, startData.name);
                        entryTypes.put(startData.entry, startData.type);
                    } catch (Exception e) {
                    }
                } else if (!record.isControl()) {
                    String name = entryNames.get(record.getEntry());
                    String type = entryTypes.get(record.getEntry());
                    if ("/Turret/TargetDegrees".equals(name) && "double".equals(type)) {
                        byte[] data = record.getRaw();
                        if (data.length == 8) {
                            double val = ByteBuffer.wrap(data).order(ByteOrder.LITTLE_ENDIAN).getDouble();
                            positionsDeg.add(val);
                        }
                    }
                }
            }
        } catch (Exception e) {
            System.out.println(
                    "Note: log ended with incomplete record (normal if robot was disabled mid-match). Recovered "
                            + positionsDeg.size() + " setpoints.");
        }

        List<Double> velocitiesDegPerSec = new ArrayList<>();
        for (int i = 0; i < positionsDeg.size(); i++) {
            if (i == 0) {
                velocitiesDegPerSec.add(0.0);
            } else {
                double delta = positionsDeg.get(i) - positionsDeg.get(i - 1);
                velocitiesDegPerSec.add(delta / DT_SECONDS);
            }
        }

        System.out.println("Extracted " + positionsDeg.size() + " setpoints ("
                + String.format("%.1f", positionsDeg.size() * DT_SECONDS) + "s at 20ms/step)");

        ObjectMapper mapper = new ObjectMapper();
        ObjectNode root = mapper.createObjectNode();
        root.put("description",
                "Turret replay from " + logFile.getName() + " (/Turret/TargetDegrees)");

        ArrayNode posArr = root.putArray("setpointsDeg");
        for (Double pt : positionsDeg) {
            posArr.add(pt);
        }

        ArrayNode velArr = root.putArray("velocitiesDegPerSec");
        for (Double vel : velocitiesDegPerSec) {
            velArr.add(vel);
        }

        mapper.writerWithDefaultPrettyPrinter().writeValue(new File(outPath), root);
        System.out.println("Written to " + outPath);
    }
}
