"""LLDB summaries for the packed tuple fields of the nested Voxelis crate."""
import lldb


def packed_value(value, size):
    """Read a tuple field of the expected byte width, falling back to LLDB on a failed read."""
    if not value.IsValid():
        return None
    if value.TypeIsPointerType() or value.GetType().IsReferenceType():
        value = value.Dereference()
        if not value.IsValid():
            return None

    field = value.GetChildMemberWithName("__0")
    if not field.IsValid() and value.GetNumChildren() == 1:
        field = value.GetChildAtIndex(0)
    if not field.IsValid() or field.GetByteSize() != size:
        return None
    error = lldb.SBError()
    raw = field.GetValueAsUnsigned(error)
    return raw if error.Success() else None


def format_blockid(valobj, internal_dict):
    """Mirror BlockId's sentinels and packed fields without inferring handle liveness."""
    raw = packed_value(valobj, 8)
    if raw is None:
        return None
    if raw == 0xffffffffffffffff:
        return "Id(INVALID)"
    if raw == 0:
        return "Id(EMPTY)"
    index = raw & 0xffffffff
    generation = (raw >> 32) & 0x7fff
    if raw >> 63:
        return f"Id(L, i: {index:08X}, g: {generation:04X})"
    mask = (raw >> 47) & 0xff
    types = (raw >> 55) & 0xff
    return f"Id(B, i: {index:08X}, g: {generation:04X}, m: {mask:02X}, t: {types:02X})"


def format_depth(valobj, internal_dict):
    """Show current depth in the high byte and the inclusive maximum in the low byte."""
    raw = packed_value(valobj, 2)
    if raw is None:
        return None
    return f"TraversalDepth(current: {raw >> 8}, max: {raw & 0xff})"


def __lldb_init_module(debugger, internal_dict):
    """Register the two concrete Rust type paths and surface LLDB's own registration errors."""
    interpreter = debugger.GetCommandInterpreter()
    for path, callback in [
        ("block_id::BlockId", format_blockid),
        ("traversal_depth::TraversalDepth", format_depth),
    ]:
        result = lldb.SBCommandReturnObject()
        function = f"{__name__}.{callback.__name__}"
        interpreter.HandleCommand(f'type summary add --python-function {function} "voxelis::core::{path}"', result)
        if not result.Succeeded():
            raise RuntimeError(f"Cannot register {path}: {result.GetError()}")
