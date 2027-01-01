/*
 * VMXPi HAL SWIG common interface.
 *
 * Derived from the MIT-licensed VMX-pi HAL sources (see
 * thirdparty/vmxpi-sdk/LICENSE.txt). Keep this file in sync with the SDK
 * headers in VMXPI_SDK_DIR.
 */
%include "stdint.i"
%include "std_string.i"
%include "typemaps.i"
%include "cdata.i"
%include "carrays.i"

%{
#include "VMXPiConstants.h"
#include "VMXErrors.h"
#include "VMXChannel.h"
#include "VMXResource.h"
#include "VMXHandlers.h"
#include "VMXResourceConfig.h"
#include "VMXIO.h"
#include "VMXCAN.h"
#include "IMUProtocol.h"
#include "AHRSProtocol.h"
#include "IVMXTimestampedAHRSDataSubscriber.h"
#include "AHRS.h"
#include "VMXPower.h"
#include "VMXTime.h"
#include "VMXVersion.h"
#include "VMXThread.h"
#include "VMXPi.h"
%}

%array_class(uint8_t, DirectBuffer);

/* Output/InOut typemaps for common primitive reference/pointer outputs */
%apply int *OUTPUT { VMXErrorCode *errcode };
%apply bool &OUTPUT { bool& };
%apply uint8_t &OUTPUT { uint8_t& };
%apply uint16_t &OUTPUT { uint16_t& };
%apply uint32_t &OUTPUT { uint32_t& };
%apply uint64_t &OUTPUT { uint64_t& };
%apply int32_t &OUTPUT { int32_t& };
%apply int64_t &OUTPUT { int64_t& };
%apply float &OUTPUT { float& };
%apply double &OUTPUT { double& };

%ignore VMXChannelCapabilityOr;
%ignore VMXChannelCapabilityAnd;

/* Wrap macros as functions - avoid macro expansion */
%rename(EXTRACT_VMX_RESOURCE_TYPE) EXTRACT_VMX_RESOURCE_TYPE_FUNC;
%rename(EXTRACT_VMX_RESOURCE_INDEX) EXTRACT_VMX_RESOURCE_INDEX_FUNC;
%rename(INVALID_VMX_RESOURCE_HANDLE) INVALID_VMX_RESOURCE_HANDLE_FUNC;

%inline %{
    static inline VMXResourceType EXTRACT_VMX_RESOURCE_TYPE_FUNC(uint16_t res_handle) {
        return (VMXResourceType)(res_handle >> 8);
    }
    static inline uint8_t EXTRACT_VMX_RESOURCE_INDEX_FUNC(uint16_t res_handle) {
        return (uint8_t)(res_handle & 0x00FF);
    }
    static inline bool INVALID_VMX_RESOURCE_HANDLE_FUNC(uint16_t vmx_res_handle) {
        return ((uint8_t)vmx_res_handle) == 255;
    }
%}

/* Expose static getInstance method - use %staticmethod feature */
%feature("staticmethod") VMXPi::getInstance;

%include "VMXPiConstants.h"
%include "VMXErrors.h"
%include "VMXChannel.h"
%include "VMXResource.h"
%include "VMXHandlers.h"
%include "VMXResourceConfig.h"
%include "VMXIO.h"
%include "VMXCAN.h"
%include "IMUProtocol.h"
%include "AHRSProtocol.h"
%include "IVMXTimestampedAHRSDataSubscriber.h"
%include "AHRS.h"
%include "VMXPower.h"
%include "VMXTime.h"
%include "VMXVersion.h"
%include "VMXThread.h"
%include "VMXPi.h"
