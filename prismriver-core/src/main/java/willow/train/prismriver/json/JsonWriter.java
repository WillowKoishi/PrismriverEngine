package willow.train.prismriver.json;

import java.util.List;
import java.util.Map;

/**
 * Pretty-printing JSON serializer for exporting edited CRH audio presets.
 */
public final class JsonWriter {

    private JsonWriter() {}

    public static String toPrettyJson(JsonNode node) {
        StringBuilder sb = new StringBuilder(1024);
        writeNode(node, sb, 0);
        sb.append('\n');
        return sb.toString();
    }

    private static void writeNode(JsonNode node, StringBuilder sb, int indent) {
        if (node == null || node.isNull()) {
            sb.append("null");
            return;
        }
        switch (node.type()) {
            case BOOLEAN -> sb.append(node.asBoolean(false) ? "true" : "false");
            case NUMBER -> {
                double d = node.asDouble(0.0);
                if (d == Math.rint(d) && !Double.isInfinite(d) && Math.abs(d) < 1e15) {
                    sb.append((long) d);
                } else {
                    sb.append(d);
                }
            }
            case STRING -> writeString(node.asString(""), sb);
            case OBJECT -> {
                Map<String, JsonNode> map = node.asObject();
                if (map.isEmpty()) {
                    sb.append("{}");
                    return;
                }
                sb.append("{\n");
                int i = 0;
                for (Map.Entry<String, JsonNode> entry : map.entrySet()) {
                    appendIndent(sb, indent + 2);
                    writeString(entry.getKey(), sb);
                    sb.append(": ");
                    writeNode(entry.getValue(), sb, indent + 2);
                    if (++i < map.size()) sb.append(',');
                    sb.append('\n');
                }
                appendIndent(sb, indent);
                sb.append('}');
            }
            case ARRAY -> {
                List<JsonNode> list = node.asArray();
                if (list.isEmpty()) {
                    sb.append("[]");
                    return;
                }
                boolean primitiveOnly = list.stream().allMatch(n -> n.isNumber() || n.isString() || n.isBoolean());
                if (primitiveOnly && list.size() <= 8) {
                    sb.append('[');
                    for (int i = 0; i < list.size(); i++) {
                        writeNode(list.get(i), sb, indent);
                        if (i + 1 < list.size()) sb.append(", ");
                    }
                    sb.append(']');
                    return;
                }
                sb.append("[\n");
                for (int i = 0; i < list.size(); i++) {
                    appendIndent(sb, indent + 2);
                    writeNode(list.get(i), sb, indent + 2);
                    if (i + 1 < list.size()) sb.append(',');
                    sb.append('\n');
                }
                appendIndent(sb, indent);
                sb.append(']');
            }
            default -> sb.append("null");
        }
    }

    private static void writeString(String s, StringBuilder sb) {
        sb.append('"');
        for (int i = 0; i < s.length(); i++) {
            char c = s.charAt(i);
            switch (c) {
                case '"' -> sb.append("\\\"");
                case '\\' -> sb.append("\\\\");
                case '\b' -> sb.append("\\b");
                case '\f' -> sb.append("\\f");
                case '\n' -> sb.append("\\n");
                case '\r' -> sb.append("\\r");
                case '\t' -> sb.append("\\t");
                default -> {
                    if (c < 0x20) {
                        sb.append(String.format("\\u%04x", (int) c));
                    } else {
                        sb.append(c);
                    }
                }
            }
        }
        sb.append('"');
    }

    private static void appendIndent(StringBuilder sb, int spaces) {
        for (int i = 0; i < spaces; i++) sb.append(' ');
    }
}
