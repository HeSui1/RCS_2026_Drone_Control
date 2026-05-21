#ifndef JUDGEMENT_UI_COMPAT_H
#define JUDGEMENT_UI_COMPAT_H

#include "Referee_System.h"

void JudgementUICompat_Init(void);
void JudgementUICompat_DeleteAll(referee_id_t *id);
void JudgementUICompat_DrawAim5(referee_id_t *id, uint8_t force_add);
void JudgementUICompat_DrawPitchText(referee_id_t *id, float pitch_deg, uint8_t force_add);
void JudgementUICompat_DrawVT03Status(referee_id_t *id, uint8_t force_add);
void JudgementUICompat_DrawFireMode(referee_id_t *id, uint8_t force_add);
void JudgementUICompat_DrawGimbalEnable(referee_id_t *id, uint8_t force_add);
void JudgementUICompat_DrawFrictionCurrent(referee_id_t *id, uint8_t force_add);
void JudgementUICompat_DrawLoaderCurrent(referee_id_t *id, uint8_t force_add);
void JudgementUICompat_DrawRecoverStatus(referee_id_t *id, uint8_t force_add);

#endif
