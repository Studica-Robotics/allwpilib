/*
 * SWIG interface for the Java VMXPi SDK bindings bundled under
 * com.studica.vmx. Regenerate the checked-in Java and JNI sources with
 * scripts/regenerate-swig.py (SWIG 4.0.2).
 */
%module(directors="1") vmxpiVendordep

%feature("director") IVMXTimestampedAHRSDataSubscriber;

/* The Java driver uses the byte[] helpers added below instead. */
%ignore sVMXCANMessage::data;

%typemap(javacode) sVMXCANMessage %{
  /** Copies {@code value} into the fixed 8-byte CAN payload, zero-padding the rest. */
  public void setData(byte[] value) {
    DirectBuffer buffer = new DirectBuffer(8);
    try {
      for (int i = 0; i < 8; i++) {
        buffer.setitem(i, (short) (i < value.length ? (value[i] & 0xFF) : 0));
      }
      setData(buffer.cast(), (short) 8);
    } finally {
      buffer.delete();
    }
  }

  /** Returns a copy of the fixed 8-byte CAN payload. */
  public byte[] getData() {
    DirectBuffer buffer = new DirectBuffer(8);
    try {
      getData(buffer.cast(), (short) 8);
      byte[] result = new byte[8];
      for (int i = 0; i < 8; i++) {
        result[i] = (byte) buffer.getitem(i);
      }
      return result;
    } finally {
      buffer.delete();
    }
  }
%}

%include "vmxpi_hal_common.i"

/* Java cannot consume the SDK's strongly typed EncoderDirection output. */
%extend VMXIO {
  int Encoder_GetDirectionInt(int encoder_res_handle, VMXErrorCode *errcode) {
    VMXIO::EncoderDirection dir;
    if (!self->Encoder_GetDirection(static_cast<VMXResourceHandle>(encoder_res_handle), dir, errcode)) {
      return -1;
    }
    return static_cast<int>(dir);
  }
}
