# A reading whose fields a sensor may leave unset: `@optional` on its own line or before the type.

@optional
float64 temperature # [degC] Air temperature.
@optional uint8 humidity 50
int32 id
@optional
# A comment between the annotation and its field.
string label
@optional int32 LIMIT=5
