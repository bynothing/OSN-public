#include "oceansim_kernel.h"

int main(void) {
    OsnAbiInfo info = {0};
    if (osn_get_abi(&info, sizeof(info)) != OSN_OK) return 1;
    if (info.config_bytes != sizeof(OsnConfig) || info.state_bytes != sizeof(OsnState)) return 2;
    return info.abi_version == OSN_ABI_VERSION ? 0 : 3;
}
