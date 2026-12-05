from SCons.Script import COMMAND_LINE_TARGETS

Import("env")

if {"uploadfs", "uploadfsota"}.intersection(COMMAND_LINE_TARGETS):
    raise RuntimeError("The OTA environment only uploads firmware.")

# The stock command enables --debug, which logs the authentication option.
env.Replace(UPLOADCMD=(
    '"$PYTHONEXE" "$PROJECT_DIR/tools/ota_upload.py" "$UPLOADER" '
    '--progress -i "$UPLOAD_PORT" -f "$SOURCE"'
))
