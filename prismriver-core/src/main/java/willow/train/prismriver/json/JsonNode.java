package willow.train.prismriver.json;

import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Lightweight, zero-dependency JSON AST node for loading and saving CRH audio presets.
 */
public final class JsonNode {

    public enum Type {
        OBJECT, ARRAY, STRING, NUMBER, BOOLEAN, NULL
    }

    private final Type type;
    private final Map<String, JsonNode> objectValue;
    private final List<JsonNode> arrayValue;
    private final String stringValue;
    private final double numberValue;
    private final boolean booleanValue;

    private JsonNode(Type type, Map<String, JsonNode> obj, List<JsonNode> arr,
                     String str, double num, boolean bool) {
        this.type = type;
        this.objectValue = obj;
        this.arrayValue = arr;
        this.stringValue = str;
        this.numberValue = num;
        this.booleanValue = bool;
    }

    public static JsonNode object() {
        return new JsonNode(Type.OBJECT, new LinkedHashMap<>(), null, null, 0.0, false);
    }

    public static JsonNode object(Map<String, JsonNode> map) {
        return new JsonNode(Type.OBJECT, new LinkedHashMap<>(map), null, null, 0.0, false);
    }

    public static JsonNode array() {
        return new JsonNode(Type.ARRAY, null, new ArrayList<>(), null, 0.0, false);
    }

    public static JsonNode array(List<JsonNode> list) {
        return new JsonNode(Type.ARRAY, null, new ArrayList<>(list), null, 0.0, false);
    }

    public static JsonNode string(String s) {
        return s == null ? nullNode() : new JsonNode(Type.STRING, null, null, s, 0.0, false);
    }

    public static JsonNode number(double d) {
        return new JsonNode(Type.NUMBER, null, null, null, d, false);
    }

    public static JsonNode bool(boolean b) {
        return new JsonNode(Type.BOOLEAN, null, null, null, 0.0, b);
    }

    public static JsonNode nullNode() {
        return new JsonNode(Type.NULL, null, null, null, 0.0, false);
    }

    public Type type() {
        return type;
    }

    public boolean isObject() { return type == Type.OBJECT; }
    public boolean isArray() { return type == Type.ARRAY; }
    public boolean isString() { return type == Type.STRING; }
    public boolean isNumber() { return type == Type.NUMBER; }
    public boolean isBoolean() { return type == Type.BOOLEAN; }
    public boolean isNull() { return type == Type.NULL; }

    public JsonNode put(String key, JsonNode value) {
        if (type != Type.OBJECT) throw new IllegalStateException("Not a JSON object");
        objectValue.put(key, value == null ? nullNode() : value);
        return this;
    }

    public JsonNode put(String key, String value) { return put(key, string(value)); }
    public JsonNode put(String key, double value) { return put(key, number(value)); }
    public JsonNode put(String key, int value) { return put(key, number(value)); }
    public JsonNode put(String key, boolean value) { return put(key, bool(value)); }

    public JsonNode add(JsonNode value) {
        if (type != Type.ARRAY) throw new IllegalStateException("Not a JSON array");
        arrayValue.add(value == null ? nullNode() : value);
        return this;
    }

    public JsonNode add(double value) { return add(number(value)); }
    public JsonNode add(String value) { return add(string(value)); }

    public Map<String, JsonNode> asObject() {
        if (type != Type.OBJECT) return Collections.emptyMap();
        return objectValue;
    }

    public List<JsonNode> asArray() {
        if (type != Type.ARRAY) return Collections.emptyList();
        return arrayValue;
    }

    public boolean has(String key) {
        return type == Type.OBJECT && objectValue.containsKey(key) && !objectValue.get(key).isNull();
    }

    public JsonNode get(String key) {
        if (type != Type.OBJECT) return null;
        return objectValue.get(key);
    }

    public String getString(String key, String defaultValue) {
        JsonNode n = get(key);
        return (n != null && n.isString()) ? n.stringValue : defaultValue;
    }

    public double getDouble(String key, double defaultValue) {
        JsonNode n = get(key);
        return (n != null && n.isNumber()) ? n.numberValue : defaultValue;
    }

    public float getFloat(String key, float defaultValue) {
        return (float) getDouble(key, defaultValue);
    }

    public int getInt(String key, int defaultValue) {
        JsonNode n = get(key);
        return (n != null && n.isNumber()) ? (int) Math.round(n.numberValue) : defaultValue;
    }

    public boolean getBoolean(String key, boolean defaultValue) {
        JsonNode n = get(key);
        return (n != null && n.isBoolean()) ? n.booleanValue : defaultValue;
    }

    public String asString(String defaultValue) {
        return type == Type.STRING ? stringValue : defaultValue;
    }

    public double asDouble(double defaultValue) {
        return type == Type.NUMBER ? numberValue : defaultValue;
    }

    public float asFloat(float defaultValue) {
        return (float) asDouble(defaultValue);
    }

    public int asInt(int defaultValue) {
        return type == Type.NUMBER ? (int) Math.round(numberValue) : defaultValue;
    }

    public boolean asBoolean(boolean defaultValue) {
        return type == Type.BOOLEAN ? booleanValue : defaultValue;
    }
}
