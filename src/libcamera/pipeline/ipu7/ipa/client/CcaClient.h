/*
 * Copyright (C) 2024 Intel Corporation.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#pragma once

#include <IntelCCA.h>

#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "CameraTypes.h"
#include "iutils/Thread.h"

#include "IPCCca.h"
#include "modules/algowrapper/IntelCca.h"

namespace icamera {

typedef struct ShmMemInfo {
    std::string mName;
    int mSize;
    void* mAddr;
    uint32_t mHandle;
    ShmMemInfo() : mName(""), mSize(0), mAddr(nullptr), mHandle(0) {}
} ShmMemInfo;

typedef struct ShmMem {
    std::string name;
    int size;
    ShmMemInfo* mem;
    bool allocated;
} ShmMem;

/*
 * CcaClient forwards the IntelCca calls to the ipa_ipu7 IPA module, which runs
 * the Intel CCA algorithms. It is registered with IntelCca::setFactory().
 */
class CcaClient : public IntelCca {
 public:
    static IntelCca* create(int cameraId, TuningMode mode);

    CcaClient(int cameraId, TuningMode mode);
    ~CcaClient() override;

    ia_err init(const cca::cca_init_params& initParams) override;
    ia_err reinitAic(const int32_t aicId) override;

    ia_err setStatsParams(const cca::cca_stats_params& params) override;

    ia_err runAEC(uint64_t frameId, const cca::cca_ae_input_params& params,
                  cca::cca_ae_results* results) override;
    ia_err runAIQ(uint64_t frameId, const cca::cca_aiq_params& params,
                  cca::cca_aiq_results* results) override;
    ia_err configAic(const cca::cca_aic_config& aicConf,
                     const cca::cca_aic_kernel_offset& kernelOffset, uint32_t* offsetPtr,
                     cca::cca_aic_terminal_config& termConfig, int32_t aicId,
                     const int32_t* statsBufToTermIds) override;
    ia_err registerAicBuf(const cca::cca_aic_terminal_config& termConfig,
                          int32_t aicId) override;
    ia_err getAicBuf(cca::cca_aic_terminal_config& termConfig, int32_t aicId) override;
    ia_err decodeStats(int32_t groupId, int64_t sequence, int32_t aicId,
                       cca::cca_out_stats* outStats) override;
    ia_err runAIC(uint64_t frameId, const cca::cca_pal_input_params* params, uint8_t bitmap,
                  int32_t aicId) override;
    ia_err updateConfigurationResolutions(const cca::cca_aic_config& aicConf,
                                          int32_t aicId, bool isKeyResChanged) override;

    ia_err getCMC(cca::cca_cmc* cmc) override;
    ia_err getMKN(ia_mkn_trg type, cca::cca_mkn* mkn) override;
    ia_err getAiqd(cca::cca_aiqd* aiqd) override;
    ia_err updateTuning(uint8_t lardTags, const ia_lard_input_params& lardParams,
                        const cca::cca_nvm& nvm, int32_t streamId) override;

    void deinit() override;

    void* allocMem(int streamId, const std::string& name, int index, int size) override;
    void freeMem(void* addr) override;

 private:
    bool allocateAllShmMems(std::vector<ShmMem>* mems);
    void releaseAllShmMems(const std::vector<ShmMem>& mems);

    bool prepareAicConfigIPC(const cca::cca_aic_config& aicCfg, ipc_cca_aic_config* ipcCfg);
    void prepareAicKernelOffsetIPC(const cca::cca_aic_kernel_offset& kernelOffset,
                                   uint32_t* offsetPtr, ipc_cca_aic_kernel_offset* ipcOffset);
    void prepareAicBufIPC(const cca::cca_aic_terminal_config& termConfig,
                          ipc_cca_aic_terminal_config* terminalConfig);

 private:
    IPCCca mIpcCca;

    ShmMemInfo mMemStruct;
    ShmMemInfo mMemInit;
    ShmMemInfo mMemReinitAic;
    ShmMemInfo mMemStats;
    ShmMemInfo mMemAEC;
    ShmMemInfo mMemAIQ;
    ShmMemInfo mMemAIC;
    ShmMemInfo mMemAICControl;
    ShmMemInfo mMemCMC;
    ShmMemInfo mMemMKN;
    ShmMemInfo mMemAIQD;
    ShmMemInfo mMemTuning;
    ShmMemInfo mMemDeinit;
    ShmMemInfo mMemDecodeStats;

    std::vector<ShmMem> mMems;

    std::unordered_map<void*, ShmMemInfo> mMemsOuter;
};
} /* namespace icamera */
