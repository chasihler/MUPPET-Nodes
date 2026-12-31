#pragma once
// Legacy intent convention: port +, starboard - for forward.
// Gonzo measured physical-forward raw: port -, starboard +.
// Keep other robot profiles on their existing convention.
namespace DrivePolarity {
constexpr float intentToRaw(float legacyIntent, bool gonzo) {
    // Keep the exact all-zero stop payload for both Gonzo axes.
    return gonzo ? (legacyIntent == 0.0f ? 0.0f : -legacyIntent) : legacyIntent;
}
constexpr float rawToForward(float raw, bool starboard, bool gonzo) {
    return (starboard != gonzo) ? -raw : raw;
}
}
