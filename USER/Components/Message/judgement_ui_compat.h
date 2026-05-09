#ifndef JUDGEMENT_UI_COMPAT_H
#define JUDGEMENT_UI_COMPAT_H

#include "Referee_System.h"

void JudgementUICompat_Init(void);
void JudgementUICompat_DeleteAll(referee_id_t *id);
void JudgementUICompat_DrawAim5(referee_id_t *id, uint8_t force_add);

#endif
