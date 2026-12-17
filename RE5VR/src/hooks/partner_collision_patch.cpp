#include "partner_collision_patch.h"
#include "d3d9_hooks.h"
#include "arm_ik.h"
#include "camera_rig_hook.h"
#include "filter_patch.h"
#include "../render/stereo_test.h"
#include "../util/log.h"
#include "../vr/xr_input.h"

#include <MinHook.h>
#include <windows.h>

#include <algorithm>
#include <atomic>
#include <cfloat>
#include <cmath>
#include <cstdint>
#include <cstring>

// ---- Why ------------------------------------------------------------------
// In Resident Evil 5 VR, Sheva (the AI or co-op partner) constantly collides
// with, pushes, and blocks the player in doorways, tight hallways, and during combat.
//
// MT Framework collision architecture:
// - cScrAdj (+0x1110 on character): Screen/Script adjust (terrain, floors, walls, scenery).
// - cObjAdj (+0x11e0 on character): Object push/bump adjust against other characters.
// - cObjAdjTree::Node (+0x8c array on cObjAdj): Primitive capsule nodes.
// - 0x00c68ac0 (exe+0x868ac0): cObjAdjTree::Node::RegisterContact
//     __thiscall on Node A (ecx), Node B at [ebp+8], contactData at [ebp+0xC].
//     Calls Node::AddContact (0x00c67ea0) at 0x00c68ad8.
//     Every playable character (Chris, Sheva, Jill, Wesker, etc.) inherits from uPlayer,
//     and their vtables all have vtable[0] == (base + 0x0077fdf0).
//     Enemies (Majini, Lickers, Reapers, bosses) do NOT have vtable[0] == (base + 0x0077fdf0).
//
// By hooking 0x00c68ac0, when both Node A and Node B belong to playable characters
// (unitA != unitB && unitA_vtable[0] == playerVtable0 && unitB_vtable[0] == playerVtable0),
// we immediately return without registering the contact.
//
// Result:
// - Chris walks smoothly through Sheva with zero bumping, pushing, or blocking.
// - Sheva walks smoothly through Chris without pushing him off aim or out of doorways.
// - Enemy physical pushing, grabbing, and collision remain 100% functional.
// - Environment, wall, floor, door, and scenery collision remain 100% functional.

namespace {

constexpr uintptr_t kOffRegisterContact        = 0x00868ac0; // RVA: 0x00c68ac0 - 0x00400000
constexpr uintptr_t kOffObjAdjApply            = 0x00867640; // RVA: 0x00c67640 - 0x00400000
constexpr uintptr_t kOffPlayerVtable0          = 0x0077fdf0; // RVA: 0x00b7fdf0 - 0x00400000
constexpr uintptr_t kOffHavokUpdate            = 0x00908060; // sHavok::update (ret 0)
constexpr uintptr_t kOffHavokProcessShapeQueries = 0x003790E0; // sHavok::processShapeQueries (0x007790E0)
constexpr uintptr_t kOffHavokTlsSlot           = 0x00e0c7c4; // Havok TLS index slot
constexpr uintptr_t kOffHavokWorldLock         = 0x00938350; // hkpWorld::lock
constexpr uintptr_t kOffHavokWorldUnlock       = 0x00937130; // hkpWorld::unlock
constexpr uintptr_t kOffHavokEntityActivate    = 0x0093ef10; // hkpEntity::activate (0x00d3ef10)
constexpr uintptr_t kOffUOmBreakDtiNamePtr     = 0x00df7ff4; // uOmBreak MtDTI name pointer (0x011f7ff4)
constexpr uintptr_t kOffUOmHavokDtiNamePtr     = 0x00dfca10; // uOmHavok MtDTI name pointer (0x011fca10)
constexpr uintptr_t kOffUOmDoorDtiNamePtr      = 0x00dfb300; // uOmDoor MtDTI name pointer (0x011fb300)
constexpr uintptr_t kOffUOmWindowDtiNamePtr    = 0x00e02f98; // uOmWindow MtDTI name pointer (0x01202f98)
constexpr uintptr_t kOffUOmLockDtiNamePtr      = 0x00dfdac4; // uOmLock MtDTI name pointer (0x011fdac4)
constexpr uintptr_t kOffUOmChainDtiNamePtr     = 0x00df8258; // uOmChain MtDTI name pointer (0x011f8258)
constexpr uintptr_t kOffUOmExplosiveDtiNamePtr = 0x00dfc038; // uOmExplosive MtDTI name pointer (0x011fc038)
constexpr uintptr_t kOffUOmFenceDtiNamePtr     = 0x00dff0a0; // uOm08ac_Fence MtDTI name pointer (0x011ff0a0)
constexpr uintptr_t kOffUOm0941DtiNamePtr      = 0x00e0118c; // uOm0941 MtDTI name pointer (0x0120118c)
constexpr uintptr_t kOffUOmPileDtiNamePtr      = 0x00dfe088; // uOmPile MtDTI name pointer (0x011fe088)
constexpr uintptr_t kOffUOmRollDtiNamePtr      = 0x00dfe358; // uOmRoll MtDTI name pointer (0x011fe358)
constexpr uintptr_t kOffUObjModelDtiNamePtr    = 0x00df74d0; // uObjModel MtDTI name pointer (0x011f74d0)
constexpr uintptr_t kOffSUnitPtr               = 0x00e340b0; // sUnit* singleton (0x012340b0)
constexpr uintptr_t kOffUOmBreakHit            = 0x006943b0; // uOmBreak::BreakOnHit (0x00a943b0)
constexpr uintptr_t kOffUOmHavokBaseHit        = 0x006d7fa0; // uOmHavok::slot65 (0x00ad7fa0)
constexpr uintptr_t kOffUOmRollHit             = 0x006ef320; // uOmRoll::slot65 (0x00aef320)
constexpr uintptr_t kOffUOmPileHit             = 0x006ecb50; // uOmPile::slot65 (0x00aecb50)
constexpr uintptr_t kOffSEnemyPtr              = 0x00db1fcc; // sEnemy* singleton (0x011b1fcc)
constexpr uintptr_t kOffUEnemyDtiNamePtr       = 0x00df4f50; // uEnemy MtDTI name pointer (0x011f4f50)
constexpr uintptr_t kOffWeaponBulletPoolPtr    = 0x00de86ac; // sWeaponBulletPool* singleton (0x011e86ac)
constexpr uintptr_t kOffShellAlloc             = 0x003f0da0; // allocHitObj / uWpShellCommon alloc (0x007f0da0)
constexpr uintptr_t kOffShellSetSegment        = 0x0079a670; // uWpShellCommon::setSegment (0x00b9a670)
constexpr uintptr_t kOffShellSetWeaponOwner    = 0x007a32d0; // uWpShellCommon::setWeaponOwner (0x00ba32d0)
constexpr uintptr_t kOffHitGetNode             = 0x00843dd0; // cHit::getNode (0x00c43dd0)
constexpr uintptr_t kOffHitGetUniqueId         = 0x008440b0; // cHit::getUniqueId (0x00c440b0)
constexpr uintptr_t kOffHitSetAttackId         = 0x00848e40; // cHitNode::setAttackId (0x00c48e40)
constexpr uintptr_t kOffHitSetDamage           = 0x00848e00; // cHitNode::setDamage (0x00c48e00)
constexpr uintptr_t kOffHitNodeGetInfo         = 0x003702a0; // cHitNode::getInfo (0x007702a0)
constexpr uintptr_t kOffSScrPtr                = 0x00e49c64; // sScr* singleton (0x01249c64)
constexpr uintptr_t kOffSEffMgrPtr             = 0x00e49c5c; // sEffMgr* singleton (0x01249c5c)
constexpr uintptr_t kOffSMatSePtr              = 0x00db1d0c; // sMatSe* singleton (0x011b1d0c)
constexpr uintptr_t kOffScrFilterCtor          = 0x000aad40; // Raycast filter ctor (0x004aad40)
constexpr uintptr_t kOffScrFilterDtor          = 0x000aae40; // Raycast filter dtor (0x004aae40)
constexpr uintptr_t kOffScrRayCast             = 0x000b95a0; // sScr::rayCast (0x004b95a0)
constexpr uintptr_t kOffScrRayCallback         = 0x0036e2d0; // Stage material attr callback (0x0076e2d0)
constexpr uintptr_t kOffSpawnStageEff          = 0x003722a0; // sEffMgr::spawnStageImpactEffect (0x007722a0)
constexpr uintptr_t kOffPlayMaterialSe         = 0x003a4680; // sMatSe::playMaterialSe (0x007a4680)

typedef void(__fastcall* RegisterContact_t)(void* thisNode, void* edxUnused, void* otherNode, void* contactData);
typedef unsigned char(__fastcall* ObjAdjApply_t)(void* thisObjAdj, void* edxUnused, float* pos,
    const float* prevPos, unsigned char useDelta, unsigned char allowY);
typedef void(__fastcall* HavokUpdate_t)(void* sHavok, void* edxUnused);
typedef void(__fastcall* HavokProcessShapeQueries_t)(void* sHavok, void* edxUnused);
typedef void(__fastcall* HavokWorldLock_t)(void* world, void* edxUnused);
typedef void(__fastcall* HavokWorldUnlock_t)(void* world, void* edxUnused);
typedef void(__fastcall* HavokEntityActivate_t)(void* entity, void* edxUnused);
typedef void(__fastcall* HavokShapeGetAabb_t)(void* shape, void* edxUnused, const void* localToWorld, float tolerance,
    void* outAabb);
typedef void(__fastcall* HavokMotionApplyPointImpulse_t)(void* motion, void* edxUnused, const float imp[4],
    const float pt[4]);
typedef const unsigned char*(__fastcall* MtObjGetDti_t)(void* obj, void* edxUnused);
typedef void(__fastcall* UOmBreakHit_t)(void* omBreak, void* edxUnused, void* rb, const float imp[4], const float pt[4],
    void* attacker, uint8_t usePointImpulse);
typedef void*(__fastcall* ShellAlloc_t)(void* pool, void* edxUnused);
typedef void(__fastcall* ShellSetSegment_t)(void* shell, void* edxUnused, const float start[3], const float end[3],
    float stepLen, void* player);
typedef void(__fastcall* ShellSetWeaponOwner_t)(void* shell, void* edxUnused, void* weapon);
typedef void*(__fastcall* HitGetNode_t)(void* cHit, void* edxUnused, uint32_t idx);
typedef uint32_t(__fastcall* HitGetUniqueId_t)(void* cHit, void* edxUnused);
typedef void(__fastcall* HitSetAttackId_t)(void* node, void* edxUnused, uint32_t atkId);
typedef void(__fastcall* HitSetDamage_t)(void* node, void* edxUnused, int32_t dmg);
typedef void*(__fastcall* HitNodeGetInfo_t)(void* node, void* edxUnused);
typedef void(__fastcall* ScrFilterCtor_t)(void* filterObj, void* edxUnused, uint32_t zero);
typedef void(__fastcall* ScrFilterDtor_t)(void* filterObj, void* edxUnused);
typedef uint32_t(__fastcall* ScrRayCast_t)(void* sScr, void* edxUnused, const float seg[8], uint32_t zero,
    void* outResult, void* queryParam);
typedef void*(__fastcall* SpawnStageEff_t)(void* sEffMgr, void* edxUnused, const uint32_t effKey[4],
    const float hitMat4x4[16], const void* spawnParam);
typedef void(__fastcall* PlayMaterialSe_t)(void* sMatSe, void* edxUnused, uint32_t matFlags, uint32_t seId,
    const float hitPos[3]);

static RegisterContact_t g_origRegisterContact = nullptr;
static ObjAdjApply_t g_origObjAdjApply = nullptr;
static HavokUpdate_t g_origHavokUpdate = nullptr;
static HavokProcessShapeQueries_t g_origHavokProcessShapeQueries = nullptr;
static HavokWorldLock_t g_worldLock = nullptr;
static HavokWorldUnlock_t g_worldUnlock = nullptr;
static HavokEntityActivate_t g_entityActivate = nullptr;
static UOmBreakHit_t g_havokBaseHit = nullptr;
static ShellAlloc_t g_shellAlloc = nullptr;
static ShellSetSegment_t g_shellSetSegment = nullptr;
static ShellSetWeaponOwner_t g_shellSetWeaponOwner = nullptr;
static HitGetNode_t g_hitGetNode = nullptr;
static HitGetUniqueId_t g_hitGetUniqueId = nullptr;
static HitSetAttackId_t g_hitSetAttackId = nullptr;
static HitSetDamage_t g_hitSetDamage = nullptr;
static HitNodeGetInfo_t g_hitNodeGetInfo = nullptr;
static ScrFilterCtor_t g_scrFilterCtor = nullptr;
static ScrFilterDtor_t g_scrFilterDtor = nullptr;
static ScrRayCast_t g_scrRayCast = nullptr;
static SpawnStageEff_t g_spawnStageEff = nullptr;
static PlayMaterialSe_t g_playMaterialSe = nullptr;
static bool g_gunBashReady = false;
static bool g_worldImpactReady = false;
static ULONGLONG g_lastGunWorldImpactMs = 0;
static float g_lastGunWorldImpactPos[3] = {};
static std::atomic<bool> g_offHandGrabbingProp{ false };
static uintptr_t g_moduleBase = 0;
static const DWORD* g_pHavokTlsIndex = nullptr;

bool ReadHavokWorldAndTls(void* sHavok, void** outWorld, DWORD* outTlsIdx)
{
    __try {
        *outWorld = *reinterpret_cast<void* const*>(static_cast<const unsigned char*>(sHavok) + 0x24);
        *outTlsIdx = g_pHavokTlsIndex ? *g_pHavokTlsIndex : TLS_OUT_OF_INDEXES;
        return (*outWorld != nullptr) && (*outTlsIdx != TLS_OUT_OF_INDEXES);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        return false;
    }
}

struct PushPrimitive {
    float a[3];
    float b[3];
    float velA[3];
    float velB[3];
    float center[3];
    float boundR;
    float radius;
    int ctrlIdx;
    int samples;
    bool isWeapon;
    const char* tag;
};

struct alignas(16) HkAabbPod {
    float min[4];
    float max[4];
};

struct alignas(16) PushHitPod {
    void* rb;
    void* userData;
    alignas(16) float imp[4];
    alignas(16) float pt[4];
    float worldPt[3];
    float hitNormal[3];
    HavokMotionApplyPointImpulse_t applyFn;
    UOmBreakHit_t specialHitFn;
    int ctrlIdx;
    float dvMag;
    float pusherSpeed;
    float mass;
    float radius;
    uint8_t mtype;
    bool useHavokBaseHit;
    bool isWeapon;
    const char* dtiName;
    const char* tag;
};

struct alignas(16) BreakHitPod {
    void* omBreak;
    void* rb;
    UOmBreakHit_t breakFn;
    alignas(16) float imp[4];
    alignas(16) float pt[4];
    float worldPt[3];
    float hitNormal[3];
    int ctrlIdx;
    float speed;
    uint8_t mtype;
    bool isWeapon;
    const char* dtiName;
    const char* tag;
};

static bool IsValidHavokCodePtr(uintptr_t addr)
{
    return g_moduleBase != 0 && addr >= (g_moduleBase + 0x1000u) && addr < (g_moduleBase + 0xB50000u);
}

static bool IsFinite3(const float v[3])
{
    return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

static const char* GetUnitDtiName(void* unit)
{
    if (!unit || reinterpret_cast<uintptr_t>(unit) < 0x10000 || g_moduleBase == 0)
        return nullptr;
    const uintptr_t* vtbl = *reinterpret_cast<const uintptr_t* const*>(unit);
    if (!vtbl || reinterpret_cast<uintptr_t>(vtbl) < 0x10000 || !IsValidHavokCodePtr(vtbl[4]))
        return nullptr;
    const unsigned char* dti = reinterpret_cast<MtObjGetDti_t>(vtbl[4])(unit, nullptr);
    if (!dti || reinterpret_cast<uintptr_t>(dti) < 0x10000)
        return nullptr;
    const char* name = *reinterpret_cast<const char* const*>(dti + 4);
    if (!name || reinterpret_cast<uintptr_t>(name) < 0x10000)
        return nullptr;
    return name;
}

static bool UnitInheritsFromDtiNamePtr(void* unit, uintptr_t dtiNamePtrRva)
{
    if (!unit || reinterpret_cast<uintptr_t>(unit) < 0x10000 || g_moduleBase == 0)
        return false;
    const void* targetName = *reinterpret_cast<const void* const*>(g_moduleBase + dtiNamePtrRva);
    if (!targetName || reinterpret_cast<uintptr_t>(targetName) < 0x10000)
        return false;
    const uintptr_t* vtbl = *reinterpret_cast<const uintptr_t* const*>(unit);
    if (!vtbl || reinterpret_cast<uintptr_t>(vtbl) < 0x10000 || !IsValidHavokCodePtr(vtbl[4]))
        return false;
    const unsigned char* dti = reinterpret_cast<MtObjGetDti_t>(vtbl[4])(unit, nullptr);
    for (int hop = 0; hop < 16 && dti && reinterpret_cast<uintptr_t>(dti) >= 0x10000; ++hop) {
        if (*reinterpret_cast<const void* const*>(dti + 4) == targetName)
            return true;
        dti = *reinterpret_cast<const unsigned char* const*>(dti + 0x10);
    }
    return false;
}

static bool IsUnbrokenUOmBreak(void* unit, UOmBreakHit_t* outBreakFn, const char** outDtiName)
{
    if (outDtiName)
        *outDtiName = nullptr;
    if (!unit || reinterpret_cast<uintptr_t>(unit) < 0x10000 || g_moduleBase == 0)
        return false;
    const void* targetName = *reinterpret_cast<const void* const*>(g_moduleBase + kOffUOmBreakDtiNamePtr);
    if (!targetName || reinterpret_cast<uintptr_t>(targetName) < 0x10000)
        return false;
    const uintptr_t* vtbl = *reinterpret_cast<const uintptr_t* const*>(unit);
    if (!vtbl || reinterpret_cast<uintptr_t>(vtbl) < 0x10000)
        return false;
    if (!IsValidHavokCodePtr(vtbl[4]) || vtbl[65] != (g_moduleBase + kOffUOmBreakHit))
        return false;

    const unsigned char* dti = reinterpret_cast<MtObjGetDti_t>(vtbl[4])(unit, nullptr);
    const char* dtiName = nullptr;
    if (dti && reinterpret_cast<uintptr_t>(dti) >= 0x10000)
        dtiName = *reinterpret_cast<const char* const*>(dti + 4);
    bool matched = false;
    for (int hop = 0; hop < 16 && dti && reinterpret_cast<uintptr_t>(dti) >= 0x10000; ++hop) {
        if (*reinterpret_cast<const void* const*>(dti + 4) == targetName) {
            matched = true;
            break;
        }
        dti = *reinterpret_cast<const unsigned char* const*>(dti + 0x10);
    }
    if (!matched)
        return false;

    if (*reinterpret_cast<const uint8_t*>(static_cast<const unsigned char*>(unit) + 0x19E0) != 0)
        return false;

    if (outDtiName)
        *outDtiName = dtiName;
    if (outBreakFn)
        *outBreakFn = reinterpret_cast<UOmBreakHit_t>(vtbl[65]);
    return true;
}

static bool IsDoorOrGateUnit(void* unit)
{
    if (!unit || reinterpret_cast<uintptr_t>(unit) < 0x10000 || g_moduleBase == 0)
        return false;
    if (UnitInheritsFromDtiNamePtr(unit, kOffUOmDoorDtiNamePtr))
        return true;
    const char* name = GetUnitDtiName(unit);
    if (!name)
        return false;
    return std::strstr(name, "Door") != nullptr
        || std::strstr(name, "Gate") != nullptr
        || std::strstr(name, "Shutter") != nullptr;
}

static bool IsNonMovableArchitecturalUnit(void* unit)
{
    if (!unit || reinterpret_cast<uintptr_t>(unit) < 0x10000 || g_moduleBase == 0)
        return false;
    return IsDoorOrGateUnit(unit)
        || UnitInheritsFromDtiNamePtr(unit, kOffUOmWindowDtiNamePtr)
        || UnitInheritsFromDtiNamePtr(unit, kOffUOmLockDtiNamePtr)
        || UnitInheritsFromDtiNamePtr(unit, kOffUOmChainDtiNamePtr)
        || UnitInheritsFromDtiNamePtr(unit, kOffUOmExplosiveDtiNamePtr)
        || UnitInheritsFromDtiNamePtr(unit, kOffUOmFenceDtiNamePtr)
        || UnitInheritsFromDtiNamePtr(unit, kOffUOm0941DtiNamePtr);
}

static bool IsPushableUOmHavok(void* unit)
{
    if (!unit || reinterpret_cast<uintptr_t>(unit) < 0x10000 || g_moduleBase == 0)
        return false;
    if (IsUnbrokenUOmBreak(unit, nullptr, nullptr) || IsNonMovableArchitecturalUnit(unit))
        return false;
    if (UnitInheritsFromDtiNamePtr(unit, kOffUOmPileDtiNamePtr)
        || UnitInheritsFromDtiNamePtr(unit, kOffUOmRollDtiNamePtr))
        return true;
    const uintptr_t* vtbl = *reinterpret_cast<const uintptr_t* const*>(unit);
    if (!vtbl || reinterpret_cast<uintptr_t>(vtbl) < 0x10000)
        return false;
    const uintptr_t fn65 = vtbl[65];
    return fn65 == (g_moduleBase + kOffUOmRollHit)
        || fn65 == (g_moduleBase + kOffUOmPileHit)
        || fn65 == (g_moduleBase + kOffUOmHavokBaseHit);
}

static bool IsPhysicsPropUnit(void* unit)
{
    if (!unit || reinterpret_cast<uintptr_t>(unit) < 0x10000 || g_moduleBase == 0)
        return false;
    if (IsNonMovableArchitecturalUnit(unit))
        return false;
    return IsPushableUOmHavok(unit)
        || UnitInheritsFromDtiNamePtr(unit, kOffUOmHavokDtiNamePtr)
        || UnitInheritsFromDtiNamePtr(unit, kOffUOmBreakDtiNamePtr);
}

static UOmBreakHit_t GetPileOrRollHitFn(void* unit, bool requireUnexposed)
{
    if (!unit || reinterpret_cast<uintptr_t>(unit) < 0x10000 || g_moduleBase == 0)
        return nullptr;
    const uintptr_t* vtbl = *reinterpret_cast<const uintptr_t* const*>(unit);
    if (!vtbl || reinterpret_cast<uintptr_t>(vtbl) < 0x10000)
        return nullptr;
    const uintptr_t fn65 = vtbl[65];
    if (fn65 != (g_moduleBase + kOffUOmPileHit) && fn65 != (g_moduleBase + kOffUOmRollHit))
        return nullptr;
    if (requireUnexposed && *reinterpret_cast<const uint8_t*>(static_cast<const unsigned char*>(unit) + 0x19E0) != 0)
        return nullptr;
    return reinterpret_cast<UOmBreakHit_t>(fn65);
}

alignas(16) static const float kIdentityHkTransform[16] = {
    1.0f, 0.0f, 0.0f, 0.0f,
    0.0f, 1.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 1.0f, 0.0f,
    0.0f, 0.0f, 0.0f, 0.0f
};

static bool ReadRbBasis(const unsigned char* rb, float B[3][3], float T[3])
{
    if (!rb)
        return false;
    for (int a = 0; a < 3; ++a) {
        const float* row = reinterpret_cast<const float*>(rb + 0xE0 + a * 0x10);
        B[a][0] = row[0];
        B[a][1] = row[1];
        B[a][2] = row[2];
        const float lenSq = B[a][0] * B[a][0] + B[a][1] * B[a][1] + B[a][2] * B[a][2];
        if (!std::isfinite(B[a][0]) || !std::isfinite(B[a][1]) || !std::isfinite(B[a][2])
            || lenSq < 0.72f || lenSq > 1.32f)
            return false;
    }
    const float* tr = reinterpret_cast<const float*>(rb + 0x110);
    T[0] = tr[0];
    T[1] = tr[1];
    T[2] = tr[2];
    return std::isfinite(T[0]) && std::isfinite(T[1]) && std::isfinite(T[2]);
}

static bool GetShapeLocalObb(void* shape, const uintptr_t* shapeVtbl, HkAabbPod& outLocal)
{
    if (!shape || !shapeVtbl)
        return false;
    reinterpret_cast<HavokShapeGetAabb_t>(shapeVtbl[7])(shape, nullptr, kIdentityHkTransform, 0.0f, &outLocal);
    if (!IsFinite3(outLocal.min) || !IsFinite3(outLocal.max))
        return false;
    for (int k = 0; k < 3; ++k) {
        if (outLocal.min[k] > outLocal.max[k] || (outLocal.max[k] - outLocal.min[k]) > 8.0f)
            return false;
    }
    return true;
}

static bool ComputeClosestAabbContact(const PushPrimitive& prim, const HkAabbPod& aabb, float maxRadius,
    float outPushN[3], float outCp[3], float outVPusher[3], float* outPenetration)
{
    bool foundSample = false;
    bool bestInside = false;
    float bestDist = 1e9f;
    float bestFaceDepth = -1e9f;
    float bestT = 0.0f;
    float bestSeg[3] = {};
    float bestCp[3] = {};
    float bestInsideNormal[3] = { 0.0f, 1.0f, 0.0f };

    const int n = prim.samples > 1 ? prim.samples : 1;
    for (int s = 0; s < n; ++s) {
        const float t = (n == 1) ? 0.0f : (static_cast<float>(s) / static_cast<float>(n - 1));
        float pSeg[3] = {};
        float cp[3] = {};
        for (int k = 0; k < 3; ++k) {
            pSeg[k] = prim.a[k] + (prim.b[k] - prim.a[k]) * t;
            cp[k] = std::clamp(pSeg[k], aabb.min[k], aabb.max[k]);
        }
        const float dx = cp[0] - pSeg[0];
        const float dy = cp[1] - pSeg[1];
        const float dz = cp[2] - pSeg[2];
        const float dist = std::sqrt(dx * dx + dy * dy + dz * dz);

        if (dist <= 1e-4f) {
            float minFaceDist = 1e9f;
            float inN[3] = {};
            for (int k = 0; k < 3; ++k) {
                const float dMin = pSeg[k] - aabb.min[k];
                if (dMin < minFaceDist) {
                    minFaceDist = dMin;
                    inN[0] = inN[1] = inN[2] = 0.0f;
                    inN[k] = 1.0f;
                }
                const float dMax = aabb.max[k] - pSeg[k];
                if (dMax < minFaceDist) {
                    minFaceDist = dMax;
                    inN[0] = inN[1] = inN[2] = 0.0f;
                    inN[k] = -1.0f;
                }
            }
            if (!foundSample || !bestInside || minFaceDist > bestFaceDepth) {
                foundSample = true;
                bestInside = true;
                bestDist = 0.0f;
                bestFaceDepth = minFaceDist;
                bestT = t;
                std::memcpy(bestSeg, pSeg, sizeof(bestSeg));
                std::memcpy(bestCp, cp, sizeof(bestCp));
                std::memcpy(bestInsideNormal, inN, sizeof(bestInsideNormal));
            }
        } else if (!bestInside && (!foundSample || dist < bestDist)) {
            foundSample = true;
            bestDist = dist;
            bestT = t;
            std::memcpy(bestSeg, pSeg, sizeof(bestSeg));
            std::memcpy(bestCp, cp, sizeof(bestCp));
        }
    }

    if (!foundSample || (!bestInside && bestDist >= maxRadius))
        return false;

    if (bestInside) {
        std::memcpy(outPushN, bestInsideNormal, sizeof(float) * 3);
        *outPenetration = (std::min)(maxRadius + bestFaceDepth, 0.14f);
    } else {
        const float invDist = 1.0f / bestDist;
        outPushN[0] = (bestCp[0] - bestSeg[0]) * invDist;
        outPushN[1] = (bestCp[1] - bestSeg[1]) * invDist;
        outPushN[2] = (bestCp[2] - bestSeg[2]) * invDist;
        *outPenetration = maxRadius - bestDist;
    }

    for (int k = 0; k < 3; ++k) {
        outCp[k] = bestCp[k];
        outVPusher[k] = prim.velA[k] + (prim.velB[k] - prim.velA[k]) * bestT;
    }
    return true;
}

static bool ComputeClosestObbContact(const PushPrimitive& prim, const float B[3][3], const float T[3],
    const HkAabbPod& localAabb, float maxRadius, float outPushN[3], float outCp[3], float outVPusher[3],
    float* outPenetration)
{
    PushPrimitive localPrim = prim;
    const float da[3] = { prim.a[0] - T[0], prim.a[1] - T[1], prim.a[2] - T[2] };
    const float db[3] = { prim.b[0] - T[0], prim.b[1] - T[1], prim.b[2] - T[2] };
    for (int k = 0; k < 3; ++k) {
        localPrim.a[k] = da[0] * B[k][0] + da[1] * B[k][1] + da[2] * B[k][2];
        localPrim.b[k] = db[0] * B[k][0] + db[1] * B[k][1] + db[2] * B[k][2];
    }
    float localN[3] = {}, localCp[3] = {};
    if (!ComputeClosestAabbContact(localPrim, localAabb, maxRadius, localN, localCp, outVPusher, outPenetration))
        return false;
    for (int i = 0; i < 3; ++i) {
        outPushN[i] = localN[0] * B[0][i] + localN[1] * B[1][i] + localN[2] * B[2][i];
        outCp[i] = T[i] + localCp[0] * B[0][i] + localCp[1] * B[1][i] + localCp[2] * B[2][i];
    }
    return true;
}

static void EvaluatePusherOnAabb(const PushPrimitive& prim, const HkAabbPod& aabb, bool useObb,
    const float B[3][3], const float T[3], const HkAabbPod& localAabb, const float com[3],
    const float linVel[3], const float angVel[3], float invMass, bool* outHit, float outImp[4], float outPt[4],
    float* outDvMag, float outBestCp[3], float outHitNormal[3], float* outPusherSpeed)
{
    *outHit = false;
    *outDvMag = 0.0f;
    *outPusherSpeed = 0.0f;

    float pushN[3] = {}, bestCp[3] = {}, vPusher[3] = {};
    float penetration = 0.0f;
    const bool contacted = useObb
        ? ComputeClosestObbContact(prim, B, T, localAabb, prim.radius, pushN, bestCp, vPusher, &penetration)
        : ComputeClosestAabbContact(prim, aabb, prim.radius, pushN, bestCp, vPusher, &penetration);
    if (!contacted)
        return;

    const float rVec[3] = { bestCp[0] - com[0], bestCp[1] - com[1], bestCp[2] - com[2] };
    const float vBody[3] = {
        linVel[0] + (angVel[1] * rVec[2] - angVel[2] * rVec[1]),
        linVel[1] + (angVel[2] * rVec[0] - angVel[0] * rVec[2]),
        linVel[2] + (angVel[0] * rVec[1] - angVel[1] * rVec[0])
    };
    const float vRel[3] = {
        vPusher[0] - vBody[0],
        vPusher[1] - vBody[1],
        vPusher[2] - vBody[2]
    };
    const float vRelN = vRel[0] * pushN[0] + vRel[1] * pushN[1] + vRel[2] * pushN[2];
    if (vRelN <= 0.05f && penetration < 0.010f)
        return;
    const float vSep = std::clamp(penetration * 2.5f, 0.0f, 0.65f);
    const float dvN = std::clamp((vRelN > 0.0f ? vRelN * 1.15f : 0.0f) + vSep, 0.0f, 7.5f);

    float vTan[3] = {
        (vRel[0] - pushN[0] * vRelN) * 0.35f,
        (vRel[1] - pushN[1] * vRelN) * 0.35f,
        (vRel[2] - pushN[2] * vRelN) * 0.35f
    };
    const float tanMag = std::sqrt(vTan[0] * vTan[0] + vTan[1] * vTan[1] + vTan[2] * vTan[2]);
    if (tanMag > 2.5f) {
        const float s = 2.5f / tanMag;
        vTan[0] *= s;
        vTan[1] *= s;
        vTan[2] *= s;
    }

    float dv[3] = {
        pushN[0] * dvN + vTan[0],
        pushN[1] * dvN + vTan[1],
        pushN[2] * dvN + vTan[2]
    };
    float dvMag = std::sqrt(dv[0] * dv[0] + dv[1] * dv[1] + dv[2] * dv[2]);
    if (dvMag <= 0.08f)
        return;
    if (dvMag > 8.0f) {
        const float s = 8.0f / dvMag;
        dv[0] *= s;
        dv[1] *= s;
        dv[2] *= s;
        dvMag = 8.0f;
    }

    const float mass = 1.0f / invMass;
    const float effMass = (mass * 28.0f) / (mass + 28.0f);
    outImp[0] = dv[0] * effMass;
    outImp[1] = dv[1] * effMass;
    outImp[2] = dv[2] * effMass;
    outImp[3] = 0.0f;
    outPt[0] = com[0] + rVec[0] * 0.65f;
    outPt[1] = com[1] + rVec[1] * 0.65f;
    outPt[2] = com[2] + rVec[2] * 0.65f;
    outPt[3] = 0.0f;
    for (int k = 0; k < 3; ++k) {
        outBestCp[k] = bestCp[k] * 100.0f;
        outHitNormal[k] = -pushN[k];
    }
    *outPusherSpeed = std::sqrt(vPusher[0] * vPusher[0] + vPusher[1] * vPusher[1] + vPusher[2] * vPusher[2]);
    *outDvMag = dvMag;
    *outHit = true;
}

static void EvaluatePusherBreakOnAabb(const PushPrimitive& prim, const HkAabbPod& aabb, bool* outBreak,
    float outImp[4], float outPt[4], float* outSpeed, float outWorldPt[3], float outHitNormal[3])
{
    *outBreak = false;
    *outSpeed = 0.0f;

    float pushN[3] = {}, bestCp[3] = {}, vPusher[3] = {};
    float penetration = 0.0f;
    if (!ComputeClosestAabbContact(prim, aabb, prim.radius + 0.012f, pushN, bestCp, vPusher, &penetration))
        return;

    const float spd = std::sqrt(vPusher[0] * vPusher[0] + vPusher[1] * vPusher[1] + vPusher[2] * vPusher[2]);
    const float vInto = vPusher[0] * pushN[0] + vPusher[1] * pushN[1] + vPusher[2] * pushN[2];
    const bool fastEnough = prim.isWeapon
        ? ((spd >= 1.55f && vInto >= 0.65f) || spd >= 2.05f)
        : ((spd >= 1.65f && vInto >= 0.70f) || spd >= 2.20f);
    if (!fastEnough)
        return;

    float dir[3] = {
        vPusher[0] * 0.7f + pushN[0] * (spd * 0.3f),
        vPusher[1] * 0.7f + pushN[1] * (spd * 0.3f),
        vPusher[2] * 0.7f + pushN[2] * (spd * 0.3f)
    };
    const float dirLen = std::sqrt(dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]);
    if (dirLen > 1e-4f) {
        const float inv = 1.0f / dirLen;
        dir[0] *= inv;
        dir[1] *= inv;
        dir[2] *= inv;
    } else {
        std::memcpy(dir, pushN, sizeof(dir));
    }

    const float mag = std::clamp(spd * 8.0f, 12.0f, 26.0f);
    outImp[0] = dir[0] * mag;
    outImp[1] = dir[1] * mag;
    outImp[2] = dir[2] * mag;
    outImp[3] = 0.0f;
    outPt[0] = bestCp[0];
    outPt[1] = bestCp[1];
    outPt[2] = bestCp[2];
    outPt[3] = 0.0f;
    for (int k = 0; k < 3; ++k) {
        outWorldPt[k] = bestCp[k] * 100.0f;
        outHitNormal[k] = -pushN[k];
    }
    *outSpeed = spd;
    *outBreak = true;
}

static int TryPushDynamicBodiesLocked(void* world, void* attacker, const PushPrimitive* prims, int primCount,
    PushHitPod* hits, int maxHits, BreakHitPod* breakHits, int maxBreakHits, int* outBreakCount,
    void* skipRb = nullptr)
{
    int hitCount = 0;
    int breakCount = 0;
    *outBreakCount = 0;
    __try {
        const unsigned char* w = static_cast<const unsigned char*>(world);
        void* fixedArr[1] = { *reinterpret_cast<void* const*>(w + 0x20) };
        void* const* islandArrays[3] = {
            *reinterpret_cast<void* const* const*>(w + 0x28),
            *reinterpret_cast<void* const* const*>(w + 0x34),
            fixedArr
        };
        int32_t islandCounts[3] = {
            *reinterpret_cast<const int32_t*>(w + 0x2C),
            *reinterpret_cast<const int32_t*>(w + 0x38),
            (fixedArr[0] != nullptr) ? 1 : 0
        };

        for (int arr = 0; arr < 3 && (hitCount < maxHits || breakCount < maxBreakHits); ++arr) {
            const bool fixedOnly = (arr == 2);
            if (fixedOnly && (!attacker || (breakCount >= maxBreakHits && hitCount >= maxHits)))
                continue;
            void* const* islands = islandArrays[arr];
            int32_t ic = islandCounts[arr];
            if (!islands || reinterpret_cast<uintptr_t>(islands) < 0x10000 || ic <= 0)
                continue;
            if (ic > 2048)
                ic = 2048;

            for (int32_t ii = 0; ii < ic; ++ii) {
                const unsigned char* island = static_cast<const unsigned char*>(islands[ii]);
                if (!island || reinterpret_cast<uintptr_t>(island) < 0x10000)
                    continue;
                void* const* entities = *reinterpret_cast<void* const* const*>(island + 0x48);
                int32_t ec = *reinterpret_cast<const int32_t*>(island + 0x4C);
                if (!entities || reinterpret_cast<uintptr_t>(entities) < 0x10000 || ec <= 0)
                    continue;
                if (ec > 2048)
                    ec = 2048;

                for (int32_t ei = 0; ei < ec; ++ei) {
                    void* rbVoid = entities[ei];
                    if (!rbVoid || rbVoid == skipRb || reinterpret_cast<uintptr_t>(rbVoid) < 0x10000)
                        continue;
                    const unsigned char* rb = static_cast<const unsigned char*>(rbVoid);
                    if (*reinterpret_cast<void* const*>(rb + 0x08) != world)
                        continue;

                    const uint8_t mtype = *reinterpret_cast<const uint8_t*>(rb + 0xD8);
                    void* userData = *reinterpret_cast<void* const*>(rb + 0x0C);

                    UOmBreakHit_t breakFn = nullptr;
                    const char* breakDti = nullptr;
                    if (userData && IsUnbrokenUOmBreak(userData, &breakFn, &breakDti)) {
                        // Never raw-push unbroken uOmBreak rigid bodies (their planks/parts float apart
                        // without shattering); only break them through uOmBreak::BreakOnHit.
                        if (attacker && breakCount < maxBreakHits) {
                            bool alreadyQueued = false;
                            for (int bi = 0; bi < breakCount; ++bi) {
                                if (breakHits[bi].omBreak == userData) {
                                    alreadyQueued = true;
                                    break;
                                }
                            }
                            if (!alreadyQueued) {
                                const float* bCom = reinterpret_cast<const float*>(rb + 0x130);
                                if (!IsFinite3(bCom) || (bCom[0] == 0.0f && bCom[1] == 0.0f && bCom[2] == 0.0f))
                                    bCom = reinterpret_cast<const float*>(rb + 0x110);
                                float bRadius = *reinterpret_cast<const float*>(rb + 0x180);
                                if (!std::isfinite(bRadius) || bRadius < 0.15f || bRadius > 3.5f)
                                    bRadius = 0.85f;
                                void* shape = *reinterpret_cast<void* const*>(rb + 0x10);
                                if (IsFinite3(bCom) && shape && reinterpret_cast<uintptr_t>(shape) >= 0x10000) {
                                    bool nearBreak = false;
                                    for (int p = 0; p < primCount; ++p) {
                                        const float dx = bCom[0] - prims[p].center[0];
                                        const float dy = bCom[1] - prims[p].center[1];
                                        const float dz = bCom[2] - prims[p].center[2];
                                        const float maxD = prims[p].boundR + bRadius + 0.50f;
                                        if (dx * dx + dy * dy + dz * dz <= maxD * maxD) {
                                            nearBreak = true;
                                            break;
                                        }
                                    }
                                    if (nearBreak) {
                                        const uintptr_t* shapeVtbl = *reinterpret_cast<const uintptr_t* const*>(shape);
                                        if (shapeVtbl && reinterpret_cast<uintptr_t>(shapeVtbl) >= 0x10000
                                            && IsValidHavokCodePtr(shapeVtbl[7])) {
                                            alignas(16) HkAabbPod bAabb = {};
                                            reinterpret_cast<HavokShapeGetAabb_t>(shapeVtbl[7])(shape, nullptr,
                                                rb + 0xE0, 0.0f, &bAabb);
                                            bool validBox = IsFinite3(bAabb.min) && IsFinite3(bAabb.max);
                                            for (int k = 0; k < 3 && validBox; ++k) {
                                                if (bAabb.min[k] > bAabb.max[k]
                                                    || (bAabb.max[k] - bAabb.min[k]) > 8.0f)
                                                    validBox = false;
                                            }
                                            if (validBox) {
                                                BreakHitPod bestB = {};
                                                bestB.omBreak = userData;
                                                bestB.rb = rbVoid;
                                                bestB.breakFn = breakFn;
                                                bestB.mtype = mtype;
                                                bestB.dtiName = breakDti;
                                                for (int p = 0; p < primCount; ++p) {
                                                    bool gotB = false;
                                                    alignas(16) float cImp[4] = {};
                                                    alignas(16) float cPt[4] = {};
                                                    float cSpd = 0.0f;
                                                    float cWpt[3] = {};
                                                    float cNorm[3] = {};
                                                    EvaluatePusherBreakOnAabb(prims[p], bAabb, &gotB, cImp, cPt, &cSpd,
                                                        cWpt, cNorm);
                                                    if (gotB && cSpd > bestB.speed) {
                                                        bestB.speed = cSpd;
                                                        bestB.ctrlIdx = prims[p].ctrlIdx;
                                                        bestB.isWeapon = prims[p].isWeapon;
                                                        bestB.tag = prims[p].tag;
                                                        std::memcpy(bestB.imp, cImp, sizeof(bestB.imp));
                                                        std::memcpy(bestB.pt, cPt, sizeof(bestB.pt));
                                                        std::memcpy(bestB.worldPt, cWpt, sizeof(bestB.worldPt));
                                                        std::memcpy(bestB.hitNormal, cNorm, sizeof(bestB.hitNormal));
                                                    }
                                                }
                                                if (bestB.speed > 0.0f)
                                                    breakHits[breakCount++] = bestB;
                                            }
                                        }
                                    }
                                }
                            }
                        }
                        continue;
                    }

                    if (hitCount >= maxHits)
                        continue;

                    if (userData && IsNonMovableArchitecturalUnit(userData))
                        continue;

                    const bool isDyn = !fixedOnly && ((mtype >= 1 && mtype <= 5) || (mtype == 8));
                    const bool isWakeableProp = !isDyn && (mtype == 6 || mtype == 7)
                        && attacker && g_havokBaseHit && IsPushableUOmHavok(userData);
                    if (!isDyn && !isWakeableProp)
                        continue;

                    float invMass = *reinterpret_cast<const float*>(rb + 0x19C);
                    if (isWakeableProp) {
                        invMass = 1.0f / 6.0f;
                    } else if (!std::isfinite(invMass) || invMass <= 1e-4f || invMass >= 1e4f) {
                        continue;
                    }

                    float objRadius = *reinterpret_cast<const float*>(rb + 0x180);
                    if (!std::isfinite(objRadius) || objRadius < 0.02f || objRadius > 3.5f) {
                        if (!isWakeableProp)
                            continue;
                        objRadius = 0.65f;
                    }

                    const float* com = reinterpret_cast<const float*>(rb + 0x130);
                    if (isWakeableProp && (!IsFinite3(com) || (com[0] == 0.0f && com[1] == 0.0f && com[2] == 0.0f)))
                        com = reinterpret_cast<const float*>(rb + 0x110);
                    const float* linVel = reinterpret_cast<const float*>(rb + 0x1A0);
                    const float* angVel = reinterpret_cast<const float*>(rb + 0x1B0);
                    if (!IsFinite3(com) || !IsFinite3(linVel) || !IsFinite3(angVel))
                        continue;

                    bool nearAny = false;
                    for (int p = 0; p < primCount; ++p) {
                        const float dx = com[0] - prims[p].center[0];
                        const float dy = com[1] - prims[p].center[1];
                        const float dz = com[2] - prims[p].center[2];
                        const float maxD = prims[p].boundR + objRadius + 0.35f;
                        if (dx * dx + dy * dy + dz * dz <= maxD * maxD) {
                            nearAny = true;
                            break;
                        }
                    }
                    if (!nearAny)
                        continue;

                    void* shape = *reinterpret_cast<void* const*>(rb + 0x10);
                    if (!shape || reinterpret_cast<uintptr_t>(shape) < 0x10000)
                        continue;
                    const uintptr_t* shapeVtbl = *reinterpret_cast<const uintptr_t* const*>(shape);
                    if (!shapeVtbl || reinterpret_cast<uintptr_t>(shapeVtbl) < 0x10000
                        || !IsValidHavokCodePtr(shapeVtbl[7]))
                        continue;

                    HavokMotionApplyPointImpulse_t applyImpulse = nullptr;
                    if (!isWakeableProp) {
                        const uintptr_t* motionVtbl = *reinterpret_cast<const uintptr_t* const*>(rb + 0xD0);
                        if (!motionVtbl || reinterpret_cast<uintptr_t>(motionVtbl) < 0x10000
                            || !IsValidHavokCodePtr(motionVtbl[19]))
                            continue;
                        applyImpulse = reinterpret_cast<HavokMotionApplyPointImpulse_t>(motionVtbl[19]);
                    }

                    const HavokShapeGetAabb_t getAabb = reinterpret_cast<HavokShapeGetAabb_t>(shapeVtbl[7]);
                    alignas(16) HkAabbPod aabb = {};
                    getAabb(shape, nullptr, rb + 0xE0, 0.0f, &aabb);
                    if (!IsFinite3(aabb.min) || !IsFinite3(aabb.max))
                        continue;
                    bool badAabb = false;
                    for (int k = 0; k < 3; ++k) {
                        if (aabb.min[k] > aabb.max[k] || (aabb.max[k] - aabb.min[k]) > 8.0f) {
                            badAabb = true;
                            break;
                        }
                    }
                    if (badAabb)
                        continue;

                    float rbB[3][3] = {};
                    float rbT[3] = {};
                    HkAabbPod localAabb = {};
                    const bool useObb = ReadRbBasis(rb, rbB, rbT) && GetShapeLocalObb(shape, shapeVtbl, localAabb);

                    PushHitPod best = {};
                    best.rb = rbVoid;
                    best.userData = userData;
                    best.applyFn = applyImpulse;
                    best.specialHitFn = nullptr;
                    best.mass = 1.0f / invMass;
                    best.radius = objRadius;
                    best.mtype = mtype;
                    best.useHavokBaseHit = isWakeableProp;
                    best.dtiName = GetUnitDtiName(userData);

                    for (int p = 0; p < primCount; ++p) {
                        bool gotHit = false;
                        alignas(16) float candImp[4] = {};
                        alignas(16) float candPt[4] = {};
                        float candDv = 0.0f;
                        float candWpt[3] = {};
                        float candNorm[3] = {};
                        float candSpd = 0.0f;
                        EvaluatePusherOnAabb(prims[p], aabb, useObb, rbB, rbT, localAabb, com, linVel, angVel, invMass,
                            &gotHit, candImp, candPt, &candDv, candWpt, candNorm, &candSpd);
                        if (gotHit && candDv > best.dvMag) {
                            best.dvMag = candDv;
                            best.pusherSpeed = candSpd;
                            best.ctrlIdx = prims[p].ctrlIdx;
                            best.isWeapon = prims[p].isWeapon;
                            best.tag = prims[p].tag;
                            std::memcpy(best.imp, candImp, sizeof(best.imp));
                            std::memcpy(best.pt, candPt, sizeof(best.pt));
                            std::memcpy(best.worldPt, candWpt, sizeof(best.worldPt));
                            std::memcpy(best.hitNormal, candNorm, sizeof(best.hitNormal));
                        }
                    }

                    if (best.dvMag > 0.0f) {
                        if (attacker && userData) {
                            if (isWakeableProp) {
                                if ((best.isWeapon && best.pusherSpeed >= 1.35f) || best.dvMag >= 1.45f)
                                    best.specialHitFn = GetPileOrRollHitFn(userData, false);
                            } else if ((best.isWeapon && best.pusherSpeed >= 1.45f) || best.dvMag >= 1.55f) {
                                best.specialHitFn = GetPileOrRollHitFn(userData, true);
                            }
                        }
                        hits[hitCount++] = best;
                    }
                }
            }
        }

        for (int i = 0; i < hitCount; ++i) {
            if (hits[i].specialHitFn && attacker) {
                hits[i].specialHitFn(hits[i].userData, nullptr, hits[i].rb, hits[i].imp, hits[i].pt, attacker, 1);
            } else if (hits[i].useHavokBaseHit) {
                g_havokBaseHit(hits[i].userData, nullptr, hits[i].rb, hits[i].imp, hits[i].pt, attacker, 1);
            } else {
                g_entityActivate(hits[i].rb, nullptr);
                hits[i].applyFn(static_cast<unsigned char*>(hits[i].rb) + 0xD0, nullptr, hits[i].imp, hits[i].pt);
            }
        }
        for (int i = 0; i < breakCount; ++i) {
            breakHits[i].breakFn(breakHits[i].omBreak, nullptr, breakHits[i].rb, breakHits[i].imp, breakHits[i].pt,
                attacker, 1);
        }
        *outBreakCount = breakCount;
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        *outBreakCount = 0;
        return 0;
    }
    return hitCount;
}

static bool SpawnGunWorldImpactVfxAndSe(const float hitPos[3], const float hitNormal[3], uint32_t matFlags)
{
    __try {
        if (!g_worldImpactReady || g_moduleBase == 0 || !g_spawnStageEff || !g_playMaterialSe || matFlags == 0u)
            return false;
        void* sEffMgr = *reinterpret_cast<void* const*>(g_moduleBase + kOffSEffMgrPtr);
        void* sMatSe = *reinterpret_cast<void* const*>(g_moduleBase + kOffSMatSePtr);
        if (!sEffMgr || reinterpret_cast<uintptr_t>(sEffMgr) < 0x10000
            || !sMatSe || reinterpret_cast<uintptr_t>(sMatSe) < 0x10000)
            return false;

        float n[3] = { hitNormal[0], hitNormal[1], hitNormal[2] };
        const float nLen = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
        if (nLen > 1e-4f) {
            const float inv = 1.0f / nLen;
            n[0] *= inv;
            n[1] *= inv;
            n[2] *= inv;
        } else {
            n[0] = 0.0f;
            n[1] = 1.0f;
            n[2] = 0.0f;
        }

        float ref[3] = { 0.0f, 1.0f, 0.0f };
        if (std::fabs(n[1]) > 0.9f) {
            ref[0] = 1.0f;
            ref[1] = 0.0f;
            ref[2] = 0.0f;
        }
        float t0[3] = {
            ref[1] * n[2] - ref[2] * n[1],
            ref[2] * n[0] - ref[0] * n[2],
            ref[0] * n[1] - ref[1] * n[0]
        };
        const float tLen = std::sqrt(t0[0] * t0[0] + t0[1] * t0[1] + t0[2] * t0[2]);
        if (tLen > 1e-4f) {
            const float inv = 1.0f / tLen;
            t0[0] *= inv;
            t0[1] *= inv;
            t0[2] *= inv;
        } else {
            t0[0] = 1.0f;
            t0[1] = 0.0f;
            t0[2] = 0.0f;
        }
        float t2[3] = {
            t0[1] * n[2] - t0[2] * n[1],
            t0[2] * n[0] - t0[0] * n[2],
            t0[0] * n[1] - t0[1] * n[0]
        };

        alignas(16) float hitMat[16] = {
            t0[0],     t0[1],     t0[2],     0.0f,
            n[0],      n[1],      n[2],      0.0f,
            t2[0],     t2[1],     t2[2],     0.0f,
            hitPos[0], hitPos[1], hitPos[2], 1.0f
        };
        // Effect cr0038 (0x38) with spawnParam+0x04 = matFlags matches Capcom's
        // exact knife world-impact filter (re5dx9.exe+79F172): sparks on metal,
        // dust/smoke on stone/dirt, wood chips on wood, etc.
        const uint32_t effKey[4] = { 0u, 0u, 0u, 0x38u };
        alignas(16) unsigned char spawnParam[40] = {};
        *reinterpret_cast<uint32_t*>(spawnParam + 0x00) = 0xFFFFFFFFu;
        *reinterpret_cast<uint32_t*>(spawnParam + 0x04) = matFlags;
        *reinterpret_cast<float*>(spawnParam + 0x10) = 1.0f;
        *reinterpret_cast<float*>(spawnParam + 0x14) = 1.0f;
        *reinterpret_cast<float*>(spawnParam + 0x18) = 1.0f;
        *reinterpret_cast<float*>(spawnParam + 0x20) = 1.0f;
        g_spawnStageEff(sEffMgr, nullptr, effKey, hitMat, spawnParam);

        // seId 0x0F = exact knife world-impact material clunk/clank at hitPos.
        // Slot bit 0 (0x01) is NULL in sMatSe+0x588; fall back to bit 4 (0x10) if no valid bit is set.
        constexpr uint32_t kValidMatSeBits = 0x0414E3F6u;
        const uint32_t seMatFlags = (matFlags & kValidMatSeBits) ? matFlags : (matFlags | 0x10u);
        g_playMaterialSe(sMatSe, nullptr, seMatFlags, 0x0Fu, hitPos);
        return true;
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        return false;
    }
}

static bool RaycastStageWorld(const float startPos[3], const float endPos[3], float outHitPos[3],
    float outHitNormal[3], uint32_t* outMatFlags)
{
    *outMatFlags = 0;
    __try {
        if (!g_worldImpactReady || g_moduleBase == 0 || !g_scrRayCast)
            return false;
        void* sScr = *reinterpret_cast<void* const*>(g_moduleBase + kOffSScrPtr);
        if (!sScr || reinterpret_cast<uintptr_t>(sScr) < 0x10000)
            return false;

        alignas(16) unsigned char queryParam[0x60] = {};
        alignas(16) unsigned char outResult[0x120] = {};
        uint32_t matAttr[6] = {};
        alignas(16) float seg[8] = {
            startPos[0], startPos[1], startPos[2], 0.0f,
            endPos[0],   endPos[1],   endPos[2],   0.0f
        };

        *reinterpret_cast<uint32_t*>(queryParam + 0x00) = 2u;
        *reinterpret_cast<uint32_t*>(queryParam + 0x04) = 0x80005C00u; // stage geometry mask (0x80005400 | 0x80005800)
        *reinterpret_cast<uint32_t*>(queryParam + 0x08) = 0xFFFFFFFFu;
        *reinterpret_cast<uint32_t*>(queryParam + 0x0C) = 0xFFFFFFFFu;
        *reinterpret_cast<uint8_t*>(queryParam + 0x10) = 1u;
        *reinterpret_cast<void**>(queryParam + 0x14) = nullptr;
        *reinterpret_cast<void**>(queryParam + 0x18) = sScr;
        *reinterpret_cast<void**>(queryParam + 0x1C) = reinterpret_cast<void*>(g_moduleBase + kOffScrRayCallback);
        *reinterpret_cast<uint32_t**>(queryParam + 0x20) = matAttr;
        *reinterpret_cast<uint8_t*>(queryParam + 0x24) = 1u;
        *reinterpret_cast<uint32_t*>(queryParam + 0x28) = 0u;
        *reinterpret_cast<uint32_t*>(queryParam + 0x2C) = 0x0Au;
        *reinterpret_cast<uint8_t*>(queryParam + 0x30) = 1u;
        *reinterpret_cast<uint8_t*>(queryParam + 0x31) = 1u;
        *reinterpret_cast<uint8_t*>(queryParam + 0x32) = 0u;
        *reinterpret_cast<float*>(queryParam + 0x34) = FLT_MAX;
        *reinterpret_cast<float*>(queryParam + 0x38) = FLT_MAX;
        *reinterpret_cast<float*>(queryParam + 0x3C) = 0.0f;
        *reinterpret_cast<uint32_t*>(queryParam + 0x40) = 0x0Fu;
        *reinterpret_cast<uint8_t*>(queryParam + 0x44) = 0u;
        *reinterpret_cast<uint8_t*>(queryParam + 0x45) = 0u;
        *reinterpret_cast<float*>(queryParam + 0x48) = 1e-5f;
        *reinterpret_cast<uint32_t*>(queryParam + 0x4C) = 3u;
        *reinterpret_cast<uint32_t*>(queryParam + 0x50) = 0u;

        const uint32_t hit = g_scrRayCast(sScr, nullptr, seg, 0u, outResult, queryParam);

        if (hit == 0u)
            return false;
        std::memcpy(outHitNormal, outResult + 0x50, sizeof(float) * 3);
        std::memcpy(outHitPos, outResult + 0x60, sizeof(float) * 3);
        *outMatFlags = matAttr[0];
        return IsFinite3(outHitPos) && IsFinite3(outHitNormal);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        return false;
    }
}

struct OffHandHeldProp {
    bool active = false;
    void* rb = nullptr;
    void* world = nullptr;
    float localOffset[3] = {};
    float localRelRot[9] = {};
    float prevHandRot[9] = {};
    bool haveRot = false;
    ULONGLONG lastTickMs = 0;
    float smoothVelM[3] = {};
    bool haveSmoothVel = false;
    static constexpr int kVelHistLen = 6;
    float velHist[kVelHistLen][3] = {};
    ULONGLONG velHistMs[kVelHistLen] = {};
    int velHistHead = 0;
    int velHistCount = 0;
};

static OffHandHeldProp g_heldProp = {};
static void* g_recentReleasedRb = nullptr;
static ULONGLONG g_recentReleasedUntilMs = 0;

static float DistSqPointToAabb(const float p[3], const HkAabbPod& box)
{
    float d2 = 0.0f;
    for (int k = 0; k < 3; ++k) {
        const float c = std::clamp(p[k], box.min[k], box.max[k]);
        const float d = p[k] - c;
        d2 += d * d;
    }
    return d2;
}

static bool ReadRbPoseAndProps(const unsigned char* rb, uint8_t mtype, void* userData, void* attacker,
    bool* outDyn, bool* outWakeable, float* outInvMass, const float** outCom)
{
    if (userData && IsNonMovableArchitecturalUnit(userData))
        return false;

    const bool isDyn = (mtype >= 1 && mtype <= 5) || (mtype == 8);
    const bool isWakeable = !isDyn && (mtype == 6 || mtype == 7)
        && attacker && g_havokBaseHit && IsPushableUOmHavok(userData);
    if (!isDyn && !isWakeable)
        return false;

    float invMass = *reinterpret_cast<const float*>(rb + 0x19C);
    if (isWakeable) {
        invMass = 1.0f / 6.0f;
    } else if (!std::isfinite(invMass) || invMass <= 1e-4f || invMass >= 1e4f) {
        return false;
    }

    const float* com = reinterpret_cast<const float*>(rb + 0x130);
    if (!IsFinite3(com) || (isWakeable && com[0] == 0.0f && com[1] == 0.0f && com[2] == 0.0f))
        com = reinterpret_cast<const float*>(rb + 0x110);
    const float* linVel = reinterpret_cast<const float*>(rb + 0x1A0);
    const float* angVel = reinterpret_cast<const float*>(rb + 0x1B0);
    if (!IsFinite3(com) || !IsFinite3(linVel) || !IsFinite3(angVel))
        return false;

    *outDyn = isDyn;
    *outWakeable = isWakeable;
    *outInvMass = invMass;
    *outCom = com;
    return true;
}

static bool FindRigidBodyInWorldLocked(void* world, void* targetRb, uint8_t* outMtype, void** outUserData)
{
    if (!world || !targetRb)
        return false;
    __try {
        const unsigned char* w = static_cast<const unsigned char*>(world);
        void* fixedArr[1] = { *reinterpret_cast<void* const*>(w + 0x20) };
        void* const* islandArrays[3] = {
            *reinterpret_cast<void* const* const*>(w + 0x28),
            *reinterpret_cast<void* const* const*>(w + 0x34),
            fixedArr
        };
        int32_t islandCounts[3] = {
            *reinterpret_cast<const int32_t*>(w + 0x2C),
            *reinterpret_cast<const int32_t*>(w + 0x38),
            (fixedArr[0] != nullptr) ? 1 : 0
        };
        for (int arr = 0; arr < 3; ++arr) {
            void* const* islands = islandArrays[arr];
            int32_t ic = islandCounts[arr];
            if (!islands || reinterpret_cast<uintptr_t>(islands) < 0x10000 || ic <= 0)
                continue;
            if (ic > 2048)
                ic = 2048;
            for (int32_t ii = 0; ii < ic; ++ii) {
                const unsigned char* island = static_cast<const unsigned char*>(islands[ii]);
                if (!island || reinterpret_cast<uintptr_t>(island) < 0x10000)
                    continue;
                void* const* entities = *reinterpret_cast<void* const* const*>(island + 0x48);
                int32_t ec = *reinterpret_cast<const int32_t*>(island + 0x4C);
                if (!entities || reinterpret_cast<uintptr_t>(entities) < 0x10000 || ec <= 0)
                    continue;
                if (ec > 2048)
                    ec = 2048;
                for (int32_t ei = 0; ei < ec; ++ei) {
                    void* rbVoid = entities[ei];
                    if (rbVoid != targetRb || reinterpret_cast<uintptr_t>(rbVoid) < 0x10000)
                        continue;
                    const unsigned char* rb = static_cast<const unsigned char*>(rbVoid);
                    if (*reinterpret_cast<void* const*>(rb + 0x08) != world)
                        return false;
                    *outMtype = *reinterpret_cast<const uint8_t*>(rb + 0xD8);
                    *outUserData = *reinterpret_cast<void* const*>(rb + 0x0C);
                    return true;
                }
            }
        }
    } __except (EXCEPTION_EXECUTE_HANDLER) {
    }
    return false;
}

static bool FindNearestGrabbableRbLocked(void* world, void* attacker, const float palmMeters[3], void** outRb,
    uint8_t* outMtype, void** outUserData, float outCom[3], HkAabbPod* outAabb = nullptr,
    float outGrabWorldPt[3] = nullptr, float outBodyBasis[3][3] = nullptr, bool* outHaveBodyBasis = nullptr)
{
    constexpr float kGrabRadiusSq = 0.035f * 0.035f;
    float bestD2 = kGrabRadiusSq;
    void* bestRb = nullptr;
    uint8_t bestMtype = 0;
    void* bestUserData = nullptr;
    float bestCom[3] = {};
    HkAabbPod bestAabb = {};
    float bestGrabPt[3] = { palmMeters[0], palmMeters[1], palmMeters[2] };
    float bestBasis[3][3] = {};
    bool bestHaveBasis = false;

    __try {
        const unsigned char* w = static_cast<const unsigned char*>(world);
        void* fixedArr[1] = { *reinterpret_cast<void* const*>(w + 0x20) };
        void* const* islandArrays[3] = {
            *reinterpret_cast<void* const* const*>(w + 0x28),
            *reinterpret_cast<void* const* const*>(w + 0x34),
            fixedArr
        };
        int32_t islandCounts[3] = {
            *reinterpret_cast<const int32_t*>(w + 0x2C),
            *reinterpret_cast<const int32_t*>(w + 0x38),
            (fixedArr[0] != nullptr) ? 1 : 0
        };
        for (int arr = 0; arr < 3; ++arr) {
            void* const* islands = islandArrays[arr];
            int32_t ic = islandCounts[arr];
            if (!islands || reinterpret_cast<uintptr_t>(islands) < 0x10000 || ic <= 0)
                continue;
            if (ic > 2048)
                ic = 2048;
            for (int32_t ii = 0; ii < ic; ++ii) {
                const unsigned char* island = static_cast<const unsigned char*>(islands[ii]);
                if (!island || reinterpret_cast<uintptr_t>(island) < 0x10000)
                    continue;
                void* const* entities = *reinterpret_cast<void* const* const*>(island + 0x48);
                int32_t ec = *reinterpret_cast<const int32_t*>(island + 0x4C);
                if (!entities || reinterpret_cast<uintptr_t>(entities) < 0x10000 || ec <= 0)
                    continue;
                if (ec > 2048)
                    ec = 2048;
                for (int32_t ei = 0; ei < ec; ++ei) {
                    void* rbVoid = entities[ei];
                    if (!rbVoid || reinterpret_cast<uintptr_t>(rbVoid) < 0x10000)
                        continue;
                    const unsigned char* rb = static_cast<const unsigned char*>(rbVoid);
                    if (*reinterpret_cast<void* const*>(rb + 0x08) != world)
                        continue;
                    void* userData = *reinterpret_cast<void* const*>(rb + 0x0C);
                    if (userData && IsUnbrokenUOmBreak(userData, nullptr, nullptr))
                        continue;
                    const uint8_t mtype = *reinterpret_cast<const uint8_t*>(rb + 0xD8);
                    bool isDyn = false, isWakeable = false;
                    float invMass = 0.0f;
                    const float* com = nullptr;
                    if (!ReadRbPoseAndProps(rb, mtype, userData, attacker, &isDyn, &isWakeable, &invMass, &com))
                        continue;
                    if (arr == 2 && !isWakeable)
                        continue;

                    float objRadius = *reinterpret_cast<const float*>(rb + 0x180);
                    if (!std::isfinite(objRadius) || objRadius < 0.02f || objRadius > 2.5f) {
                        if (!isWakeable)
                            continue;
                        objRadius = 0.65f;
                    }
                    const float dx = com[0] - palmMeters[0];
                    const float dy = com[1] - palmMeters[1];
                    const float dz = com[2] - palmMeters[2];
                    const float broadR = objRadius + 0.50f;
                    if (dx * dx + dy * dy + dz * dz > broadR * broadR)
                        continue;

                    void* shape = *reinterpret_cast<void* const*>(rb + 0x10);
                    if (!shape || reinterpret_cast<uintptr_t>(shape) < 0x10000)
                        continue;
                    const uintptr_t* shapeVtbl = *reinterpret_cast<const uintptr_t* const*>(shape);
                    if (!shapeVtbl || reinterpret_cast<uintptr_t>(shapeVtbl) < 0x10000
                        || !IsValidHavokCodePtr(shapeVtbl[7]))
                        continue;

                    float B[3][3] = {};
                    float T[3] = {};
                    HkAabbPod localAabb = {};
                    const bool haveBasis = ReadRbBasis(rb, B, T);
                    const bool useObb = haveBasis && GetShapeLocalObb(shape, shapeVtbl, localAabb);

                    float d2 = 1e9f;
                    HkAabbPod candAabb = {};
                    float candGrabPt[3] = { palmMeters[0], palmMeters[1], palmMeters[2] };
                    if (useObb) {
                        const float dp[3] = { palmMeters[0] - T[0], palmMeters[1] - T[1], palmMeters[2] - T[2] };
                        float palmLocal[3] = {};
                        for (int k = 0; k < 3; ++k)
                            palmLocal[k] = dp[0] * B[k][0] + dp[1] * B[k][1] + dp[2] * B[k][2];
                        d2 = DistSqPointToAabb(palmLocal, localAabb);
                        if (d2 <= bestD2) {
                            float cpLocal[3] = {
                                std::clamp(palmLocal[0], localAabb.min[0], localAabb.max[0]),
                                std::clamp(palmLocal[1], localAabb.min[1], localAabb.max[1]),
                                std::clamp(palmLocal[2], localAabb.min[2], localAabb.max[2])
                            };
                            for (int i = 0; i < 3; ++i)
                                candGrabPt[i] = T[i] + cpLocal[0] * B[0][i] + cpLocal[1] * B[1][i] + cpLocal[2] * B[2][i];
                            candAabb = localAabb;
                        }
                    } else {
                        alignas(16) HkAabbPod aabb = {};
                        reinterpret_cast<HavokShapeGetAabb_t>(shapeVtbl[7])(shape, nullptr, rb + 0xE0, 0.0f, &aabb);
                        if (!IsFinite3(aabb.min) || !IsFinite3(aabb.max))
                            continue;
                        bool bad = false;
                        for (int k = 0; k < 3; ++k) {
                            if (aabb.min[k] > aabb.max[k] || (aabb.max[k] - aabb.min[k]) > 5.0f) {
                                bad = true;
                                break;
                            }
                        }
                        if (bad)
                            continue;
                        d2 = DistSqPointToAabb(palmMeters, aabb);
                        if (d2 <= bestD2) {
                            for (int k = 0; k < 3; ++k)
                                candGrabPt[k] = std::clamp(palmMeters[k], aabb.min[k], aabb.max[k]);
                            candAabb = aabb;
                        }
                    }

                    if (d2 <= bestD2) {
                        bestD2 = d2;
                        bestRb = rbVoid;
                        bestMtype = mtype;
                        bestUserData = userData;
                        if (isWakeable && com == reinterpret_cast<const float*>(rb + 0x110)) {
                            if (useObb) {
                                const float midL[3] = {
                                    (localAabb.min[0] + localAabb.max[0]) * 0.5f,
                                    (localAabb.min[1] + localAabb.max[1]) * 0.5f,
                                    (localAabb.min[2] + localAabb.max[2]) * 0.5f
                                };
                                for (int i = 0; i < 3; ++i)
                                    bestCom[i] = T[i] + midL[0] * B[0][i] + midL[1] * B[1][i] + midL[2] * B[2][i];
                            } else {
                                bestCom[0] = (candAabb.min[0] + candAabb.max[0]) * 0.5f;
                                bestCom[1] = (candAabb.min[1] + candAabb.max[1]) * 0.5f;
                                bestCom[2] = (candAabb.min[2] + candAabb.max[2]) * 0.5f;
                            }
                        } else {
                            bestCom[0] = com[0];
                            bestCom[1] = com[1];
                            bestCom[2] = com[2];
                        }
                        bestAabb = candAabb;
                        std::memcpy(bestGrabPt, candGrabPt, sizeof(bestGrabPt));
                        bestHaveBasis = haveBasis;
                        if (haveBasis)
                            std::memcpy(bestBasis, B, sizeof(bestBasis));
                    }
                }
            }
        }
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        bestRb = nullptr;
    }

    if (!bestRb)
        return false;
    *outRb = bestRb;
    *outMtype = bestMtype;
    *outUserData = bestUserData;
    std::memcpy(outCom, bestCom, sizeof(bestCom));
    if (outAabb)
        *outAabb = bestAabb;
    if (outGrabWorldPt)
        std::memcpy(outGrabWorldPt, bestGrabPt, sizeof(bestGrabPt));
    if (outBodyBasis && bestHaveBasis)
        std::memcpy(outBodyBasis, bestBasis, sizeof(bestBasis));
    if (outHaveBodyBasis)
        *outHaveBodyBasis = bestHaveBasis;
    return true;
}

static void ClearOffHandHeldProp()
{
    g_heldProp = {};
    g_offHandGrabbingProp.store(false, std::memory_order_release);
}

static void UpdateOffHandHeldProp(void* world, const ArmIkPushGeometry& geom, bool swapHands, bool charLeftHanded)
{
    if (!world || !g_worldLock || !g_worldUnlock || !g_entityActivate) {
        ClearOffHandHeldProp();
        return;
    }

    const int armIdx = charLeftHanded ? 1 : 0;
    const int ctrlIdx = swapHands ? (1 - armIdx) : armIdx;
    const bool grabHeld = XrInput_IsOffHandWorldGrabHeld();
    static bool s_prevGrabHeld = false;
    const bool grabRising = grabHeld && !s_prevGrabHeld;
    s_prevGrabHeld = grabHeld;
    const bool handOk = geom.handValid[armIdx] && IsFinite3(geom.handPos[armIdx]) && IsFinite3(geom.handVel[armIdx]);

    if (g_heldProp.active && g_heldProp.world != world)
        ClearOffHandHeldProp();

    if (!grabHeld || !handOk) {
        if (grabRising && !handOk) {
            Log_Printf("HandPhysics: OFF-HAND GRAB MISS (handOk=0 arm=%d)", armIdx);
        }
        if (g_heldProp.active && g_heldProp.rb && g_heldProp.world == world) {
            float throwPulse = 0.0f;
            const float handVelM[3] = {
                handOk ? geom.handVel[armIdx][0] * 0.01f : 0.0f,
                handOk ? geom.handVel[armIdx][1] * 0.01f : 0.0f,
                handOk ? geom.handVel[armIdx][2] * 0.01f : 0.0f
            };
            float peakVel[3] = {
                g_heldProp.haveSmoothVel ? g_heldProp.smoothVelM[0] : handVelM[0],
                g_heldProp.haveSmoothVel ? g_heldProp.smoothVelM[1] : handVelM[1],
                g_heldProp.haveSmoothVel ? g_heldProp.smoothVelM[2] : handVelM[2]
            };
            float peakSpdSq = peakVel[0] * peakVel[0] + peakVel[1] * peakVel[1] + peakVel[2] * peakVel[2];
            const float handSpdSq = handVelM[0] * handVelM[0] + handVelM[1] * handVelM[1] + handVelM[2] * handVelM[2];
            if (handSpdSq > peakSpdSq) {
                peakSpdSq = handSpdSq;
                std::memcpy(peakVel, handVelM, sizeof(peakVel));
            }
            const ULONGLONG releaseNow = GetTickCount64();
            const int histCount = (std::min)(g_heldProp.velHistCount, OffHandHeldProp::kVelHistLen);
            for (int hi = 0; hi < histCount; ++hi) {
                if (releaseNow - g_heldProp.velHistMs[hi] <= 90ull) {
                    const float* hv = g_heldProp.velHist[hi];
                    const float hvSq = hv[0] * hv[0] + hv[1] * hv[1] + hv[2] * hv[2];
                    if (hvSq > peakSpdSq) {
                        peakSpdSq = hvSq;
                        peakVel[0] = hv[0];
                        peakVel[1] = hv[1];
                        peakVel[2] = hv[2];
                    }
                }
            }
            const float peakSpd = std::sqrt(peakSpdSq);
            g_worldLock(world, nullptr);
            uint8_t mtype = 0;
            void* userData = nullptr;
            if (FindRigidBodyInWorldLocked(world, g_heldProp.rb, &mtype, &userData)) {
                const bool isDyn = (mtype >= 1 && mtype <= 5) || (mtype == 8);
                if (isDyn) {
                    __try {
                        unsigned char* rb = static_cast<unsigned char*>(g_heldProp.rb);
                        float* linVel = reinterpret_cast<float*>(rb + 0x1A0);
                        float* angVel = reinterpret_cast<float*>(rb + 0x1B0);
                        if (IsFinite3(linVel) && IsFinite3(angVel)) {
                            if (peakSpd < 0.25f) {
                                // Gentle release/stack: settle velocity so placed objects don't bounce or tip.
                                linVel[0] = peakVel[0] * 0.25f;
                                linVel[1] = (std::min)(peakVel[1] * 0.25f, 0.05f);
                                linVel[2] = peakVel[2] * 0.25f;
                                angVel[0] *= 0.20f;
                                angVel[1] *= 0.20f;
                                angVel[2] *= 0.20f;
                            } else {
                                const float tBoost = std::clamp((peakSpd - 0.25f) / 0.60f, 0.0f, 1.0f);
                                const float scale = 0.60f + tBoost * 1.30f;
                                float vx = peakVel[0] * scale;
                                float vz = peakVel[2] * scale;
                                const float horizSpd = std::sqrt(vx * vx + vz * vz);
                                float vy = peakVel[1] * scale + (std::min)(horizSpd * 0.12f, 1.8f);
                                const float vMag = std::sqrt(vx * vx + vy * vy + vz * vz);
                                if (vMag > 24.0f) {
                                    const float s = 24.0f / vMag;
                                    vx *= s;
                                    vy *= s;
                                    vz *= s;
                                }
                                linVel[0] = vx;
                                linVel[1] = vy;
                                linVel[2] = vz;
                                const float wMag = std::sqrt(angVel[0] * angVel[0] + angVel[1] * angVel[1]
                                    + angVel[2] * angVel[2]);
                                if (wMag > 12.0f) {
                                    const float ws = 12.0f / wMag;
                                    angVel[0] *= ws;
                                    angVel[1] *= ws;
                                    angVel[2] *= ws;
                                }
                                if (peakSpd >= 0.65f)
                                    throwPulse = std::clamp(peakSpd * 0.08f, 0.08f, 0.40f);
                            }
                            g_entityActivate(g_heldProp.rb, nullptr);
                        }
                    } __except (EXCEPTION_EXECUTE_HANDLER) {
                    }
                }
            }
            g_worldUnlock(world, nullptr);
            if (throwPulse > 0.0f)
                XrInput_Pulse(ctrlIdx, throwPulse, 0.025f);
            g_recentReleasedRb = g_heldProp.rb;
            g_recentReleasedUntilMs = GetTickCount64() + 350ull;
            ClearOffHandHeldProp();
        }
        return;
    }

    const float palmM[3] = {
        geom.handPos[armIdx][0] * 0.01f,
        geom.handPos[armIdx][1] * 0.01f,
        geom.handPos[armIdx][2] * 0.01f
    };
    const float handVelM[3] = {
        geom.handVel[armIdx][0] * 0.01f,
        geom.handVel[armIdx][1] * 0.01f,
        geom.handVel[armIdx][2] * 0.01f
    };
    void* attacker = ArmIk_GetLocalPlayerWeaponOrChar();
    const ULONGLONG now = GetTickCount64();

    if (!g_heldProp.active) {
        void* candRb = nullptr;
        uint8_t mtype = 0;
        void* userData = nullptr;
        float candCom[3] = {};
        HkAabbPod candAabb = {};
        float candGrabPt[3] = { palmM[0], palmM[1], palmM[2] };
        float candBodyBasis[3][3] = {};
        bool haveBodyBasis = false;
        g_worldLock(world, nullptr);
        const bool found = FindNearestGrabbableRbLocked(world, attacker, palmM, &candRb, &mtype, &userData, candCom,
            &candAabb, candGrabPt, candBodyBasis, &haveBodyBasis);
        if (found) {
            if ((mtype == 6 || mtype == 7) && attacker && g_havokBaseHit && IsPushableUOmHavok(userData)) {
                alignas(16) float wakeImp[4] = { 0.0f, 0.25f, 0.0f, 0.0f };
                alignas(16) float hitPt[4] = { candCom[0], candCom[1], candCom[2], 0.0f };
                g_havokBaseHit(userData, nullptr, candRb, wakeImp, hitPt, attacker, 1);
            } else {
                g_entityActivate(candRb, nullptr);
            }
        }
        g_worldUnlock(world, nullptr);

        if (found) {
            float off[3] = { candCom[0] - candGrabPt[0], candCom[1] - candGrabPt[1], candCom[2] - candGrabPt[2] };
            const float rawLen = std::sqrt(off[0] * off[0] + off[1] * off[1] + off[2] * off[2]);
            if (rawLen > 0.06f) {
                const float s = (rawLen - 0.015f) / rawLen;
                off[0] *= s;
                off[1] *= s;
                off[2] *= s;
            }
            const float offLen = std::sqrt(off[0] * off[0] + off[1] * off[1] + off[2] * off[2]);
            if (offLen > 0.38f) {
                const float s = 0.38f / offLen;
                off[0] *= s;
                off[1] *= s;
                off[2] *= s;
            }
            g_heldProp.active = true;
            g_heldProp.rb = candRb;
            g_heldProp.world = world;
            g_heldProp.lastTickMs = now;
            g_heldProp.smoothVelM[0] = 0.0f;
            g_heldProp.smoothVelM[1] = 0.0f;
            g_heldProp.smoothVelM[2] = 0.0f;
            g_heldProp.haveSmoothVel = false;
            g_heldProp.velHistHead = 0;
            g_heldProp.velHistCount = 0;
            g_recentReleasedRb = nullptr;
            g_recentReleasedUntilMs = 0;
            if (geom.handRotValid[armIdx]) {
                const float* r = geom.handRot[armIdx];
                g_heldProp.localOffset[0] = off[0] * r[0] + off[1] * r[1] + off[2] * r[2];
                g_heldProp.localOffset[1] = off[0] * r[3] + off[1] * r[4] + off[2] * r[5];
                g_heldProp.localOffset[2] = off[0] * r[6] + off[1] * r[7] + off[2] * r[8];
                std::memcpy(g_heldProp.prevHandRot, r, sizeof(g_heldProp.prevHandRot));
                if (haveBodyBasis) {
                    for (int a = 0; a < 3; ++a) {
                        for (int b = 0; b < 3; ++b) {
                            const float* hb = r + b * 3;
                            g_heldProp.localRelRot[a * 3 + b] = candBodyBasis[a][0] * hb[0]
                                + candBodyBasis[a][1] * hb[1] + candBodyBasis[a][2] * hb[2];
                        }
                    }
                    g_heldProp.haveRot = true;
                } else {
                    g_heldProp.haveRot = false;
                }
            } else {
                std::memcpy(g_heldProp.localOffset, off, sizeof(g_heldProp.localOffset));
                g_heldProp.haveRot = false;
            }
            g_offHandGrabbingProp.store(true, std::memory_order_release);
            XrInput_Pulse(ctrlIdx, 0.35f, 0.03f);
            Log_Printf("HandPhysics: OFF-HAND GRABBED rb=%p (%s)", candRb, GetUnitDtiName(userData));
        } else if (grabRising) {
            Log_Printf("HandPhysics: OFF-HAND GRAB MISS (handOk=1 palm=%.2f,%.2f,%.2f)",
                palmM[0], palmM[1], palmM[2]);
        }
        return;
    }

    bool stillValid = true;
    g_worldLock(world, nullptr);
    uint8_t mtype = 0;
    void* userData = nullptr;
    if (!FindRigidBodyInWorldLocked(world, g_heldProp.rb, &mtype, &userData)) {
        stillValid = false;
    } else if ((mtype == 6 || mtype == 7) && attacker && g_havokBaseHit && IsPushableUOmHavok(userData)) {
        alignas(16) float wakeImp[4] = { 0.0f, 0.25f, 0.0f, 0.0f };
        alignas(16) float wakePt[4] = { palmM[0], palmM[1], palmM[2], 0.0f };
        g_havokBaseHit(userData, nullptr, g_heldProp.rb, wakeImp, wakePt, attacker, 1);
    } else if ((mtype >= 1 && mtype <= 5) || mtype == 8) {
        __try {
            unsigned char* rb = static_cast<unsigned char*>(g_heldProp.rb);
            const float* com = reinterpret_cast<const float*>(rb + 0x130);
            float* linVel = reinterpret_cast<float*>(rb + 0x1A0);
            float* angVel = reinterpret_cast<float*>(rb + 0x1B0);
            if (!IsFinite3(com) || !IsFinite3(linVel) || !IsFinite3(angVel)) {
                stillValid = false;
            } else {
                const float dPalmX = com[0] - palmM[0];
                const float dPalmY = com[1] - palmM[1];
                const float dPalmZ = com[2] - palmM[2];
                if (dPalmX * dPalmX + dPalmY * dPalmY + dPalmZ * dPalmZ > 1.8f * 1.8f) {
                    stillValid = false;
                } else {
                    float worldOff[3] = { g_heldProp.localOffset[0], g_heldProp.localOffset[1], g_heldProp.localOffset[2] };
                    if (g_heldProp.haveRot && geom.handRotValid[armIdx]) {
                        const float* r = geom.handRot[armIdx];
                        for (int k = 0; k < 3; ++k) {
                            worldOff[k] = g_heldProp.localOffset[0] * r[0 + k]
                                + g_heldProp.localOffset[1] * r[3 + k]
                                + g_heldProp.localOffset[2] * r[6 + k];
                        }
                    }
                    const float targetCom[3] = {
                        palmM[0] + worldOff[0],
                        palmM[1] + worldOff[1],
                        palmM[2] + worldOff[2]
                    };
                    float vx = handVelM[0] + (targetCom[0] - com[0]) * 22.0f;
                    float vy = handVelM[1] + (targetCom[1] - com[1]) * 22.0f;
                    float vz = handVelM[2] + (targetCom[2] - com[2]) * 22.0f;
                    const float vMag = std::sqrt(vx * vx + vy * vy + vz * vz);
                    if (vMag > 22.0f) {
                        const float s = 22.0f / vMag;
                        vx *= s;
                        vy *= s;
                        vz *= s;
                    }
                    linVel[0] = vx;
                    linVel[1] = vy;
                    linVel[2] = vz;

                    const float dt = std::clamp(static_cast<float>(now - g_heldProp.lastTickMs) * 0.001f, 0.004f, 0.05f);
                    float handW[3] = { 0.0f, 0.0f, 0.0f };
                    float curB[3][3] = {};
                    float curT[3] = {};
                    const bool haveCurB = ReadRbBasis(rb, curB, curT);
                    if (g_heldProp.haveRot && geom.handRotValid[armIdx] && haveCurB) {
                        const float* h = geom.handRot[armIdx];
                        float targetB[3][3] = {};
                        for (int a = 0; a < 3; ++a) {
                            for (int k = 0; k < 3; ++k) {
                                targetB[a][k] = g_heldProp.localRelRot[a * 3 + 0] * h[0 + k]
                                    + g_heldProp.localRelRot[a * 3 + 1] * h[3 + k]
                                    + g_heldProp.localRelRot[a * 3 + 2] * h[6 + k];
                            }
                        }
                        float sVec[3] = { 0.0f, 0.0f, 0.0f };
                        float tr = 0.0f;
                        for (int a = 0; a < 3; ++a) {
                            sVec[0] += 0.5f * (curB[a][1] * targetB[a][2] - curB[a][2] * targetB[a][1]);
                            sVec[1] += 0.5f * (curB[a][2] * targetB[a][0] - curB[a][0] * targetB[a][2]);
                            sVec[2] += 0.5f * (curB[a][0] * targetB[a][1] - curB[a][1] * targetB[a][0]);
                            tr += curB[a][0] * targetB[a][0] + curB[a][1] * targetB[a][1] + curB[a][2] * targetB[a][2];
                        }
                        const float sinT = std::sqrt(sVec[0] * sVec[0] + sVec[1] * sVec[1] + sVec[2] * sVec[2]);
                        const float cosT = std::clamp((tr - 1.0f) * 0.5f, -1.0f, 1.0f);
                        float rotErr[3] = { 0.0f, 0.0f, 0.0f };
                        if (sinT > 1e-5f) {
                            const float theta = std::atan2(sinT, cosT);
                            const float k = theta / sinT;
                            rotErr[0] = sVec[0] * k;
                            rotErr[1] = sVec[1] * k;
                            rotErr[2] = sVec[2] * k;
                        } else if (cosT < 0.0f) {
                            float bestLenSq = -1.0f;
                            float bestAxis[3] = { 0.0f, 1.0f, 0.0f };
                            for (int a = 0; a < 3; ++a) {
                                const float sumA[3] = {
                                    curB[a][0] + targetB[a][0],
                                    curB[a][1] + targetB[a][1],
                                    curB[a][2] + targetB[a][2]
                                };
                                const float lsq = sumA[0] * sumA[0] + sumA[1] * sumA[1] + sumA[2] * sumA[2];
                                if (lsq > bestLenSq) {
                                    bestLenSq = lsq;
                                    bestAxis[0] = sumA[0];
                                    bestAxis[1] = sumA[1];
                                    bestAxis[2] = sumA[2];
                                }
                            }
                            if (bestLenSq > 1e-6f) {
                                const float invL = 3.14159265f / std::sqrt(bestLenSq);
                                rotErr[0] = bestAxis[0] * invL;
                                rotErr[1] = bestAxis[1] * invL;
                                rotErr[2] = bestAxis[2] * invL;
                            }
                        }
                        float wx = rotErr[0] * 24.0f;
                        float wy = rotErr[1] * 24.0f;
                        float wz = rotErr[2] * 24.0f;
                        const float wMag = std::sqrt(wx * wx + wy * wy + wz * wz);
                        if (wMag > 22.0f) {
                            const float s = 22.0f / wMag;
                            wx *= s;
                            wy *= s;
                            wz *= s;
                        }
                        angVel[0] = wx;
                        angVel[1] = wy;
                        angVel[2] = wz;

                        const float* p = g_heldProp.prevHandRot;
                        float hwx = 0.0f, hwy = 0.0f, hwz = 0.0f;
                        for (int row = 0; row < 3; ++row) {
                            const float* a = p + row * 3;
                            const float* b = h + row * 3;
                            hwx += a[1] * b[2] - a[2] * b[1];
                            hwy += a[2] * b[0] - a[0] * b[2];
                            hwz += a[0] * b[1] - a[1] * b[0];
                        }
                        const float inv2Dt = 0.5f / dt;
                        hwx *= inv2Dt;
                        hwy *= inv2Dt;
                        hwz *= inv2Dt;
                        const float hwMag = std::sqrt(hwx * hwx + hwy * hwy + hwz * hwz);
                        if (hwMag > 15.0f) {
                            const float s = 15.0f / hwMag;
                            hwx *= s;
                            hwy *= s;
                            hwz *= s;
                        }
                        handW[0] = hwx;
                        handW[1] = hwy;
                        handW[2] = hwz;
                        std::memcpy(g_heldProp.prevHandRot, h, sizeof(g_heldProp.prevHandRot));
                    } else {
                        angVel[0] *= 0.5f;
                        angVel[1] *= 0.5f;
                        angVel[2] *= 0.5f;
                        if (geom.handRotValid[armIdx])
                            std::memcpy(g_heldProp.prevHandRot, geom.handRot[armIdx], sizeof(g_heldProp.prevHandRot));
                    }

                    float tang[3] = {
                        handW[1] * worldOff[2] - handW[2] * worldOff[1],
                        handW[2] * worldOff[0] - handW[0] * worldOff[2],
                        handW[0] * worldOff[1] - handW[1] * worldOff[0]
                    };
                    const float tMag = std::sqrt(tang[0] * tang[0] + tang[1] * tang[1] + tang[2] * tang[2]);
                    if (tMag > 4.0f) {
                        const float s = 4.0f / tMag;
                        tang[0] *= s;
                        tang[1] *= s;
                        tang[2] *= s;
                    }
                    const float sampleV[3] = {
                        handVelM[0] + tang[0],
                        handVelM[1] + tang[1],
                        handVelM[2] + tang[2]
                    };
                    if (!g_heldProp.haveSmoothVel) {
                        std::memcpy(g_heldProp.smoothVelM, sampleV, sizeof(g_heldProp.smoothVelM));
                        g_heldProp.haveSmoothVel = true;
                    } else {
                        for (int k = 0; k < 3; ++k)
                            g_heldProp.smoothVelM[k] = g_heldProp.smoothVelM[k] * 0.55f + sampleV[k] * 0.45f;
                    }
                    const int slotIdx = g_heldProp.velHistHead % OffHandHeldProp::kVelHistLen;
                    std::memcpy(g_heldProp.velHist[slotIdx], sampleV, sizeof(sampleV));
                    g_heldProp.velHistMs[slotIdx] = now;
                    g_heldProp.velHistHead = (slotIdx + 1) % OffHandHeldProp::kVelHistLen;
                    if (g_heldProp.velHistCount < OffHandHeldProp::kVelHistLen)
                        ++g_heldProp.velHistCount;

                    g_heldProp.lastTickMs = now;
                    g_entityActivate(g_heldProp.rb, nullptr);
                }
            }
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            stillValid = false;
        }
    } else {
        stillValid = false;
    }
    g_worldUnlock(world, nullptr);

    if (!stillValid)
        ClearOffHandHeldProp();
}

static bool IsKnifeWeaponId(int wid)
{
    return wid == 0x01 || wid == 0x0E || wid == 0x14 || wid == 0x23 || wid == 0x24;
}

static void PushHavokObjectsWithHandsAndGun(void* world, const ArmIkPushGeometry& geom, bool swapHands,
    float outPulse[2], bool outBreakPulse[2], void* skipRb = nullptr, int skipHandArm = -1)
{
    outPulse[0] = 0.0f;
    outPulse[1] = 0.0f;
    outBreakPulse[0] = false;
    outBreakPulse[1] = false;
    if (!world || !g_worldLock || !g_worldUnlock || !g_entityActivate)
        return;

    PushPrimitive prims[3] = {};
    int primCount = 0;
    constexpr float kToMeters = 0.01f;

    const char* handTags[2] = { "left hand", "right hand" };
    for (int i = 0; i < 2; ++i) {
        if (i == skipHandArm)
            continue;
        if (!geom.handValid[i] || !IsFinite3(geom.handPos[i]) || !IsFinite3(geom.handVel[i]))
            continue;
        PushPrimitive& pr = prims[primCount++];
        for (int k = 0; k < 3; ++k) {
            pr.a[k] = geom.handPos[i][k] * kToMeters;
            pr.b[k] = pr.a[k];
            pr.center[k] = pr.a[k];
            pr.velA[k] = geom.handVel[i][k] * kToMeters;
            pr.velB[k] = pr.velA[k];
        }
        pr.radius = 0.024f;
        pr.boundR = pr.radius;
        pr.ctrlIdx = swapHands ? (1 - i) : i;
        pr.samples = 1;
        pr.isWeapon = false;
        pr.tag = handTags[i];
    }

    if (geom.gunValid && IsFinite3(geom.gunStart) && IsFinite3(geom.gunEnd)
        && IsFinite3(geom.gunStartVel) && IsFinite3(geom.gunEndVel)) {
        PushPrimitive& pr = prims[primCount++];
        float halfSq = 0.0f;
        for (int k = 0; k < 3; ++k) {
            pr.a[k] = geom.gunStart[k] * kToMeters;
            pr.b[k] = geom.gunEnd[k] * kToMeters;
            pr.center[k] = (pr.a[k] + pr.b[k]) * 0.5f;
            pr.velA[k] = geom.gunStartVel[k] * kToMeters;
            pr.velB[k] = geom.gunEndVel[k] * kToMeters;
            const float hk = (pr.b[k] - pr.a[k]) * 0.5f;
            halfSq += hk * hk;
        }
        pr.radius = 0.032f;
        pr.boundR = std::sqrt(halfSq) + pr.radius;
        pr.ctrlIdx = swapHands ? (1 - geom.gunHandIdx) : geom.gunHandIdx;
        if (pr.ctrlIdx < 0 || pr.ctrlIdx > 1)
            pr.ctrlIdx = 1;
        pr.samples = 7;
        pr.isWeapon = true;
        pr.tag = "gun";
    }

    if (primCount == 0)
        return;

    void* attacker = ArmIk_GetLocalPlayerWeaponOrChar();
    constexpr int kMaxPushHits = 16;
    constexpr int kMaxBreakHits = 2;
    alignas(16) PushHitPod hits[kMaxPushHits] = {};
    alignas(16) BreakHitPod breakHits[kMaxBreakHits] = {};
    int broken = 0;

    g_worldLock(world, nullptr);
    const int applied = TryPushDynamicBodiesLocked(world, attacker, prims, primCount, hits, kMaxPushHits, breakHits,
        kMaxBreakHits, &broken, skipRb);
    g_worldUnlock(world, nullptr);

    if (applied > 0) {
        static ULONGLONG s_lastLogMs = 0;
        static int s_logCount = 0;
        const ULONGLONG now = GetTickCount64();
        for (int i = 0; i < applied; ++i) {
            const int c = hits[i].ctrlIdx;
            if (c >= 0 && c <= 1 && hits[i].dvMag > outPulse[c])
                outPulse[c] = hits[i].dvMag;
            if (s_logCount < 5 || (now - s_lastLogMs >= 3000ull)) {
                ++s_logCount;
                s_lastLogMs = now;
                Log_Printf("HandPhysics: pushed rb=%p (%s%s) via %s (type=%u mass=%.1fkg r=%.2fm dv=%.2f m/s)",
                    hits[i].rb, hits[i].dtiName ? hits[i].dtiName : "unknown",
                    hits[i].useHavokBaseHit ? " wake" : "", hits[i].tag ? hits[i].tag : "hand",
                    static_cast<unsigned>(hits[i].mtype), hits[i].mass, hits[i].radius, hits[i].dvMag);
            }
        }
    }

    for (int i = 0; i < broken; ++i) {
        const int c = breakHits[i].ctrlIdx;
        if (c >= 0 && c <= 1)
            outBreakPulse[c] = true;
        Log_Printf("HandPhysics: BROKE %s=%p (rb=%p mtype=%u) via %s at %.2f m/s",
            breakHits[i].dtiName ? breakHits[i].dtiName : "uOmBreak", breakHits[i].omBreak, breakHits[i].rb,
            static_cast<unsigned>(breakHits[i].mtype), breakHits[i].tag ? breakHits[i].tag : "hand",
            breakHits[i].speed);
    }
}

static bool IsUEnemyUnit(void* unit)
{
    return UnitInheritsFromDtiNamePtr(unit, kOffUEnemyDtiNamePtr);
}

struct GunBashCooldownEntry {
    void* enemy;
    ULONGLONG lastHitMs;
};

struct GunBashHitPod {
    void* enemy;
    int hp;
    int dmg;
    float speed;
    float hitPt[3];
    float segStart[3];
    float segEnd[3];
};

static bool TryGunBashEnemiesLocked(void* player, void* weapon, const ArmIkPushGeometry& geom, ULONGLONG nowMs,
    GunBashCooldownEntry* cooldowns, int maxCooldowns, GunBashHitPod* outHit)
{
    __try {
        if (!player || !weapon || g_moduleBase == 0 || !g_gunBashReady)
            return false;
        void* sEnemy = *reinterpret_cast<void* const*>(g_moduleBase + kOffSEnemyPtr);
        void* pool = *reinterpret_cast<void* const*>(g_moduleBase + kOffWeaponBulletPoolPtr);
        if (!sEnemy || reinterpret_cast<uintptr_t>(sEnemy) < 0x10000
            || !pool || reinterpret_cast<uintptr_t>(pool) < 0x10000)
            return false;

        uint32_t enemyCount = *reinterpret_cast<const uint32_t*>(static_cast<const unsigned char*>(sEnemy) + 0x24);
        void* const* enemies = *reinterpret_cast<void* const* const*>(static_cast<const unsigned char*>(sEnemy) + 0x30);
        if (!enemies || reinterpret_cast<uintptr_t>(enemies) < 0x10000 || enemyCount == 0)
            return false;
        if (enemyCount > 64u)
            enemyCount = 64u;

        const float gunMid[3] = {
            (geom.gunStart[0] + geom.gunEnd[0]) * 0.5f,
            (geom.gunStart[1] + geom.gunEnd[1]) * 0.5f,
            (geom.gunStart[2] + geom.gunEnd[2]) * 0.5f
        };

        void* bestEnemy = nullptr;
        int bestHp = 0;
        float bestDistCm = 11.0f;
        float bestSpeedMps = 0.0f;
        float bestHitPt[3] = {};
        float bestIntoDir[3] = {};
        float bestVelDir[3] = {};

        for (uint32_t ei = 0; ei < enemyCount; ++ei) {
            void* enemy = enemies[ei];
            if (!enemy || enemy == player || reinterpret_cast<uintptr_t>(enemy) < 0x10000)
                continue;
            if (!IsUEnemyUnit(enemy))
                continue;
            const unsigned char* eb = static_cast<const unsigned char*>(enemy);
            const int16_t hp = *reinterpret_cast<const int16_t*>(eb + 0x1364);
            if (hp <= 0 || *reinterpret_cast<const uint8_t*>(eb + 0x1E24) != 0)
                continue;

            bool onCooldown = false;
            for (int ci = 0; ci < maxCooldowns; ++ci) {
                if (cooldowns[ci].enemy == enemy && (nowMs - cooldowns[ci].lastHitMs) < 420ull) {
                    onCooldown = true;
                    break;
                }
            }
            if (onCooldown)
                continue;

            const float* enemyRoot = reinterpret_cast<const float*>(eb + 0x30);
            if (!IsFinite3(enemyRoot))
                continue;
            const float rdx = enemyRoot[0] - gunMid[0];
            const float rdy = enemyRoot[1] - gunMid[1];
            const float rdz = enemyRoot[2] - gunMid[2];
            if ((rdx * rdx + rdy * rdy + rdz * rdz) > (240.0f * 240.0f))
                continue;

            float candPts[33][3] = {};
            int candCount = 0;

            const unsigned char* joints = *reinterpret_cast<const unsigned char* const*>(eb + 0x318);
            if (joints && reinterpret_cast<uintptr_t>(joints) >= 0x10000) {
                for (int j = 0; j < 32 && candCount < 32; ++j) {
                    const float* wMat = reinterpret_cast<const float*>(joints + j * 0x90 + 0x50);
                    if (std::fabs(wMat[15] - 1.0f) > 0.05f)
                        break;
                    const float jp[3] = { wMat[12], wMat[13], wMat[14] };
                    if (!IsFinite3(jp))
                        continue;
                    const float jdx = jp[0] - enemyRoot[0];
                    const float jdy = jp[1] - enemyRoot[1];
                    const float jdz = jp[2] - enemyRoot[2];
                    if ((jdx * jdx + jdy * jdy + jdz * jdz) > (220.0f * 220.0f))
                        continue;
                    std::memcpy(candPts[candCount++], jp, sizeof(float) * 3);
                }
            }

            float eBestDist = 1e9f;
            float eBestHitPt[3] = {};
            float eBestIntoDir[3] = {};
            float eBestVelDir[3] = {};
            float eBestSpeedMps = 0.0f;

            constexpr int kSamples = 7;
            for (int s = 0; s < kSamples; ++s) {
                const float t = static_cast<float>(s) / static_cast<float>(kSamples - 1);
                float gPos[3] = {};
                float gVelMps[3] = {};
                for (int k = 0; k < 3; ++k) {
                    gPos[k] = geom.gunStart[k] + (geom.gunEnd[k] - geom.gunStart[k]) * t;
                    gVelMps[k] = (geom.gunStartVel[k] + (geom.gunEndVel[k] - geom.gunStartVel[k]) * t) * 0.01f;
                }
                const float spd = std::sqrt(gVelMps[0] * gVelMps[0] + gVelMps[1] * gVelMps[1] + gVelMps[2] * gVelMps[2]);

                // 1. Live enemy skeleton joints
                for (int c = 0; c < candCount; ++c) {
                    const float dx = candPts[c][0] - gPos[0];
                    const float dy = candPts[c][1] - gPos[1];
                    const float dz = candPts[c][2] - gPos[2];
                    const float dist = std::sqrt(dx * dx + dy * dy + dz * dz);
                    if (dist < eBestDist) {
                        eBestDist = dist;
                        std::memcpy(eBestHitPt, candPts[c], sizeof(eBestHitPt));
                        if (dist > 1e-3f) {
                            const float inv = 1.0f / dist;
                            eBestIntoDir[0] = dx * inv;
                            eBestIntoDir[1] = dy * inv;
                            eBestIntoDir[2] = dz * inv;
                        }
                        eBestSpeedMps = spd;
                        if (spd > 1e-4f) {
                            const float invS = 1.0f / spd;
                            eBestVelDir[0] = gVelMps[0] * invS;
                            eBestVelDir[1] = gVelMps[1] * invS;
                            eBestVelDir[2] = gVelMps[2] * invS;
                        }
                    }
                }

                // 2. Vertical torso fallback segment (+25 cm .. +165 cm)
                const float segA[3] = { enemyRoot[0], enemyRoot[1] + 25.0f, enemyRoot[2] };
                const float segB[3] = { enemyRoot[0], enemyRoot[1] + 165.0f, enemyRoot[2] };
                const float segTy = std::clamp((gPos[1] - segA[1]) / (segB[1] - segA[1]), 0.0f, 1.0f);
                const float closest[3] = {
                    segA[0],
                    segA[1] + (segB[1] - segA[1]) * segTy,
                    segA[2]
                };
                const float dx = closest[0] - gPos[0];
                const float dy = closest[1] - gPos[1];
                const float dz = closest[2] - gPos[2];
                const float dist = std::sqrt(dx * dx + dy * dy + dz * dz);
                if (dist < eBestDist) {
                    eBestDist = dist;
                    std::memcpy(eBestHitPt, closest, sizeof(eBestHitPt));
                    if (dist > 1e-3f) {
                        const float inv = 1.0f / dist;
                        eBestIntoDir[0] = dx * inv;
                        eBestIntoDir[1] = dy * inv;
                        eBestIntoDir[2] = dz * inv;
                    }
                    eBestSpeedMps = spd;
                    if (spd > 1e-4f) {
                        const float invS = 1.0f / spd;
                        eBestVelDir[0] = gVelMps[0] * invS;
                        eBestVelDir[1] = gVelMps[1] * invS;
                        eBestVelDir[2] = gVelMps[2] * invS;
                    }
                }
            }

            if (eBestDist > bestDistCm)
                continue;
            const float vInto = (eBestVelDir[0] * eBestIntoDir[0] + eBestVelDir[1] * eBestIntoDir[1]
                + eBestVelDir[2] * eBestIntoDir[2]) * eBestSpeedMps;
            if (!((eBestSpeedMps >= 1.65f && vInto >= 0.70f) || eBestSpeedMps >= 2.20f))
                continue;

            bestDistCm = eBestDist;
            bestEnemy = enemy;
            bestHp = hp;
            bestSpeedMps = eBestSpeedMps;
            std::memcpy(bestHitPt, eBestHitPt, sizeof(bestHitPt));
            std::memcpy(bestIntoDir, eBestIntoDir, sizeof(bestIntoDir));
            std::memcpy(bestVelDir, eBestVelDir, sizeof(bestVelDir));
        }

        if (!bestEnemy)
            return false;

        float dir[3] = {
            bestVelDir[0] * 0.7f + bestIntoDir[0] * 0.3f,
            bestVelDir[1] * 0.7f + bestIntoDir[1] * 0.3f,
            bestVelDir[2] * 0.7f + bestIntoDir[2] * 0.3f
        };
        float dirLen = std::sqrt(dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]);
        if (dirLen <= 1e-4f) {
            std::memcpy(dir, bestIntoDir, sizeof(dir));
            dirLen = std::sqrt(dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]);
        }
        if (dirLen > 1e-4f) {
            const float inv = 1.0f / dirLen;
            dir[0] *= inv;
            dir[1] *= inv;
            dir[2] *= inv;
        } else {
            dir[0] = 0.0f;
            dir[1] = 0.0f;
            dir[2] = 1.0f;
        }

        float segStart[3] = {};
        float segEnd[3] = {};
        for (int k = 0; k < 3; ++k) {
            segStart[k] = bestHitPt[k] - dir[k] * 20.0f;
            segEnd[k] = bestHitPt[k] + dir[k] * 20.0f;
        }

        void* shell = g_shellAlloc(pool, nullptr);
        if (!shell || reinterpret_cast<uintptr_t>(shell) < 0x10000)
            return false;

        g_shellSetSegment(shell, nullptr, segStart, segEnd, 200.0f, player);
        *reinterpret_cast<uint8_t*>(static_cast<unsigned char*>(shell) + 0x1D10) = 1;
        g_shellSetWeaponOwner(shell, nullptr, weapon);

        unsigned char* shellBytes = static_cast<unsigned char*>(shell);
        unsigned char* weaponBytes = static_cast<unsigned char*>(weapon);
        const unsigned char* playerBytes = static_cast<const unsigned char*>(player);

        void* node = g_hitGetNode(shellBytes + 0x1290, nullptr, 0);
        if (!node || reinterpret_cast<uintptr_t>(node) < 0x10000)
            return false;

        unsigned char* nodeBytes = static_cast<unsigned char*>(node);
        *reinterpret_cast<uint32_t*>(nodeBytes + 0xC8) = g_hitGetUniqueId(weaponBytes + 0x1290, nullptr);
        *reinterpret_cast<uint32_t*>(nodeBytes + 0xCC) = *reinterpret_cast<const uint32_t*>(playerBytes + 0x1358);
        *reinterpret_cast<uint32_t*>(nodeBytes + 0xD0) = *reinterpret_cast<const uint32_t*>(playerBytes + 0x135C);
        *reinterpret_cast<void**>(nodeBytes + 0xD4) = shell;
        *reinterpret_cast<void**>(nodeBytes + 0xD8) = *reinterpret_cast<void* const*>(weaponBytes + 0x129C);
        *reinterpret_cast<uint32_t*>(nodeBytes + 0xDC) = 0;
        *reinterpret_cast<uint32_t*>(nodeBytes + 0xE0) = 0;

        constexpr uint32_t kAtkPlayerBluntMelee = 0x0A;
        const int dmg = std::clamp(static_cast<int>(bestSpeedMps * 55.0f), 85, 160);
        g_hitSetAttackId(node, nullptr, kAtkPlayerBluntMelee);
        g_hitSetDamage(node, nullptr, dmg);

        void* info = g_hitNodeGetInfo(node, nullptr);
        if (info && reinterpret_cast<uintptr_t>(info) >= 0x10000)
            *reinterpret_cast<uint8_t*>(static_cast<unsigned char*>(info) + 0x3F0) = 1;
        void* param = *reinterpret_cast<void* const*>(nodeBytes + 0xC0);
        if (param && reinterpret_cast<uintptr_t>(param) >= 0x10000)
            *reinterpret_cast<float*>(static_cast<unsigned char*>(param) + 0x3C) = 0.0f;

        int slot = 0;
        ULONGLONG oldest = ~0ull;
        for (int ci = 0; ci < maxCooldowns; ++ci) {
            if (cooldowns[ci].enemy == bestEnemy) {
                slot = ci;
                break;
            }
            if (!cooldowns[ci].enemy || cooldowns[ci].lastHitMs < oldest) {
                oldest = cooldowns[ci].lastHitMs;
                slot = ci;
            }
        }
        cooldowns[slot].enemy = bestEnemy;
        cooldowns[slot].lastHitMs = nowMs;

        outHit->enemy = bestEnemy;
        outHit->hp = bestHp;
        outHit->dmg = dmg;
        outHit->speed = bestSpeedMps;
        std::memcpy(outHit->hitPt, bestHitPt, sizeof(outHit->hitPt));
        std::memcpy(outHit->segStart, segStart, sizeof(outHit->segStart));
        std::memcpy(outHit->segEnd, segEnd, sizeof(outHit->segEnd));
        return true;
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        return false;
    }
}

static void TryGunBashEnemies(const ArmIkPushGeometry& geom, bool swapHands)
{
    if (!g_gunBashReady || !geom.gunValid || CameraRigHook_IsGunMeleeFirstPersonActive())
        return;
    if (!IsFinite3(geom.gunStart) || !IsFinite3(geom.gunEnd)
        || !IsFinite3(geom.gunStartVel) || !IsFinite3(geom.gunEndVel))
        return;

    void* player = nullptr;
    void* weapon = nullptr;
    int weaponId = -1;
    if (!ArmIk_GetLocalPlayerAndWeapon(&player, &weapon, &weaponId))
        return;
    if (IsKnifeWeaponId(weaponId))
        return;

    static GunBashCooldownEntry s_cooldowns[16] = {};
    GunBashHitPod hit = {};
    if (TryGunBashEnemiesLocked(player, weapon, geom, GetTickCount64(), s_cooldowns, 16, &hit)) {
        int gunCtrl = swapHands ? (1 - geom.gunHandIdx) : geom.gunHandIdx;
        if (gunCtrl < 0 || gunCtrl > 1)
            gunCtrl = 1;
        XrInput_Pulse(gunCtrl, 0.95f, 0.09f);
        Log_Printf("HandPhysics: GUN BASH enemy=%p (hp=%d dmg=%d) at %.2f m/s",
            hit.enemy, hit.hp, hit.dmg, hit.speed);
    }
}

static bool IsUObjModelUnit(void* unit)
{
    return UnitInheritsFromDtiNamePtr(unit, kOffUObjModelDtiNamePtr);
}

static float DistSqSegmentToPoint(const float a[3], const float b[3], const float p[3], float outSegPt[3])
{
    const float ab[3] = { b[0] - a[0], b[1] - a[1], b[2] - a[2] };
    const float abLenSq = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
    float t = 0.0f;
    if (abLenSq > 1e-6f) {
        t = ((p[0] - a[0]) * ab[0] + (p[1] - a[1]) * ab[1] + (p[2] - a[2]) * ab[2]) / abLenSq;
        t = std::clamp(t, 0.0f, 1.0f);
    }
    outSegPt[0] = a[0] + ab[0] * t;
    outSegPt[1] = a[1] + ab[1] * t;
    outSegPt[2] = a[2] + ab[2] * t;
    const float dx = p[0] - outSegPt[0];
    const float dy = p[1] - outSegPt[1];
    const float dz = p[2] - outSegPt[2];
    return dx * dx + dy * dy + dz * dz;
}

static float DistSqSegmentToSegment(const float p1[3], const float q1[3], const float p2[3], const float q2[3],
    float outC1[3], float outC2[3])
{
    const float d1[3] = { q1[0] - p1[0], q1[1] - p1[1], q1[2] - p1[2] };
    const float d2[3] = { q2[0] - p2[0], q2[1] - p2[1], q2[2] - p2[2] };
    const float r[3] = { p1[0] - p2[0], p1[1] - p2[1], p1[2] - p2[2] };
    const float a = d1[0] * d1[0] + d1[1] * d1[1] + d1[2] * d1[2];
    const float e = d2[0] * d2[0] + d2[1] * d2[1] + d2[2] * d2[2];
    const float f = d2[0] * r[0] + d2[1] * r[1] + d2[2] * r[2];
    float s = 0.0f, t = 0.0f;

    if (a <= 1e-6f && e <= 1e-6f) {
        std::memcpy(outC1, p1, sizeof(float) * 3);
        std::memcpy(outC2, p2, sizeof(float) * 3);
        return r[0] * r[0] + r[1] * r[1] + r[2] * r[2];
    }
    if (a <= 1e-6f) {
        t = std::clamp(f / e, 0.0f, 1.0f);
    } else {
        const float c = d1[0] * r[0] + d1[1] * r[1] + d1[2] * r[2];
        if (e <= 1e-6f) {
            s = std::clamp(-c / a, 0.0f, 1.0f);
        } else {
            const float b = d1[0] * d2[0] + d1[1] * d2[1] + d1[2] * d2[2];
            const float denom = a * e - b * b;
            s = (denom != 0.0f) ? std::clamp((b * f - c * e) / denom, 0.0f, 1.0f) : 0.0f;
            t = (b * s + f) / e;
            if (t < 0.0f) {
                t = 0.0f;
                s = std::clamp(-c / a, 0.0f, 1.0f);
            } else if (t > 1.0f) {
                t = 1.0f;
                s = std::clamp((b - c) / a, 0.0f, 1.0f);
            }
        }
    }
    for (int k = 0; k < 3; ++k) {
        outC1[k] = p1[k] + d1[k] * s;
        outC2[k] = p2[k] + d2[k] * t;
    }
    const float dx = outC1[0] - outC2[0];
    const float dy = outC1[1] - outC2[1];
    const float dz = outC1[2] - outC2[2];
    return dx * dx + dy * dy + dz * dz;
}

static bool TestSegVsHitPrim(const float segA[3], const float segB[3], float padCm, const unsigned char* prim,
    float outHitPt[3], float* outDistCm, uint32_t* outPrimType)
{
    if (!prim || reinterpret_cast<uintptr_t>(prim) < 0x10000)
        return false;
    const uint32_t primType = *reinterpret_cast<const uint32_t*>(prim + 0x04);
    *outPrimType = primType;

    if (primType == 5u) { // Sphere: center +0x10, radius +0x1C
        const float* center = reinterpret_cast<const float*>(prim + 0x10);
        const float radius = *reinterpret_cast<const float*>(prim + 0x1C);
        if (!IsFinite3(center) || !std::isfinite(radius) || radius <= 0.0f || radius > 400.0f)
            return false;
        float segPt[3] = {};
        const float d = std::sqrt(DistSqSegmentToPoint(segA, segB, center, segPt));
        if (d > radius + padCm)
            return false;
        std::memcpy(outHitPt, center, sizeof(float) * 3);
        *outDistCm = (std::max)(0.0f, d - radius);
        return true;
    }

    if (primType == 6u) { // Capsule: p0 +0x10, p1 +0x20, radius +0x30
        const float* p0 = reinterpret_cast<const float*>(prim + 0x10);
        const float* p1 = reinterpret_cast<const float*>(prim + 0x20);
        const float radius = *reinterpret_cast<const float*>(prim + 0x30);
        if (!IsFinite3(p0) || !IsFinite3(p1) || !std::isfinite(radius) || radius <= 0.0f || radius > 400.0f)
            return false;
        float ptA[3] = {}, ptB[3] = {};
        const float d = std::sqrt(DistSqSegmentToSegment(segA, segB, p0, p1, ptA, ptB));
        if (d > radius + padCm)
            return false;
        std::memcpy(outHitPt, ptB, sizeof(float) * 3);
        *outDistCm = (std::max)(0.0f, d - radius);
        return true;
    }

    if (primType == 7u) { // AABB: min +0x10, max +0x20
        const float* bMin = reinterpret_cast<const float*>(prim + 0x10);
        const float* bMax = reinterpret_cast<const float*>(prim + 0x20);
        if (!IsFinite3(bMin) || !IsFinite3(bMax))
            return false;
        for (int k = 0; k < 3; ++k) {
            if (bMin[k] > bMax[k] || (bMax[k] - bMin[k]) > 800.0f)
                return false;
        }
        float bestD2 = 1e12f;
        float bestCp[3] = {};
        constexpr int kSamples = 7;
        for (int s = 0; s < kSamples; ++s) {
            const float t = static_cast<float>(s) / static_cast<float>(kSamples - 1);
            float cp[3] = {};
            float d2 = 0.0f;
            for (int k = 0; k < 3; ++k) {
                const float pk = segA[k] + (segB[k] - segA[k]) * t;
                cp[k] = std::clamp(pk, bMin[k], bMax[k]);
                const float dk = pk - cp[k];
                d2 += dk * dk;
            }
            if (d2 < bestD2) {
                bestD2 = d2;
                std::memcpy(bestCp, cp, sizeof(bestCp));
            }
        }
        const float d = std::sqrt(bestD2);
        if (d > padCm)
            return false;
        std::memcpy(outHitPt, bestCp, sizeof(float) * 3);
        *outDistCm = d;
        return true;
    }

    if (primType == 8u) { // OBB: axes +0x10/+0x20/+0x30, center +0x40, halfExt +0x50
        const float* axisX = reinterpret_cast<const float*>(prim + 0x10);
        const float* axisY = reinterpret_cast<const float*>(prim + 0x20);
        const float* axisZ = reinterpret_cast<const float*>(prim + 0x30);
        const float* center = reinterpret_cast<const float*>(prim + 0x40);
        const float* halfExt = reinterpret_cast<const float*>(prim + 0x50);
        if (!IsFinite3(axisX) || !IsFinite3(axisY) || !IsFinite3(axisZ)
            || !IsFinite3(center) || !IsFinite3(halfExt))
            return false;
        for (int k = 0; k < 3; ++k) {
            if (halfExt[k] <= 0.0f || halfExt[k] > 600.0f)
                return false;
        }
        float bestD2 = 1e12f;
        float bestClamped[3] = {};
        constexpr int kSamples = 7;
        for (int s = 0; s < kSamples; ++s) {
            const float t = static_cast<float>(s) / static_cast<float>(kSamples - 1);
            float d[3] = {};
            for (int k = 0; k < 3; ++k)
                d[k] = (segA[k] + (segB[k] - segA[k]) * t) - center[k];
            const float local[3] = {
                d[0] * axisX[0] + d[1] * axisX[1] + d[2] * axisX[2],
                d[0] * axisY[0] + d[1] * axisY[1] + d[2] * axisY[2],
                d[0] * axisZ[0] + d[1] * axisZ[1] + d[2] * axisZ[2]
            };
            float clamped[3] = {};
            float d2 = 0.0f;
            for (int k = 0; k < 3; ++k) {
                clamped[k] = std::clamp(local[k], -halfExt[k], halfExt[k]);
                const float dk = local[k] - clamped[k];
                d2 += dk * dk;
            }
            if (d2 < bestD2) {
                bestD2 = d2;
                std::memcpy(bestClamped, clamped, sizeof(bestClamped));
            }
        }
        const float dist = std::sqrt(bestD2);
        if (dist > padCm)
            return false;
        for (int k = 0; k < 3; ++k) {
            outHitPt[k] = center[k]
                + bestClamped[0] * axisX[k]
                + bestClamped[1] * axisY[k]
                + bestClamped[2] * axisZ[k];
        }
        *outDistCm = dist;
        return true;
    }

    return false;
}

struct BreakableHitPod {
    void* unit;
    const char* dtiName;
    uint32_t primType;
    float speed;
};

static int TryGunBashBreakablesLocked(void* player, void* weapon, const ArmIkPushGeometry& geom, bool hasSweep,
    const float prevEnd[3], ULONGLONG nowMs, GunBashCooldownEntry* cooldowns, int maxCooldowns,
    BreakableHitPod* outHits, int maxOutHits)
{
    int outCount = 0;
    __try {
        if (!player || !weapon || g_moduleBase == 0 || !g_gunBashReady)
            return 0;
        void* sUnit = *reinterpret_cast<void* const*>(g_moduleBase + kOffSUnitPtr);
        void* pool = *reinterpret_cast<void* const*>(g_moduleBase + kOffWeaponBulletPoolPtr);
        if (!sUnit || reinterpret_cast<uintptr_t>(sUnit) < 0x10000
            || !pool || reinterpret_cast<uintptr_t>(pool) < 0x10000)
            return 0;

        const float startSpd = std::sqrt(geom.gunStartVel[0] * geom.gunStartVel[0]
            + geom.gunStartVel[1] * geom.gunStartVel[1] + geom.gunStartVel[2] * geom.gunStartVel[2]) * 0.01f;
        const float endSpd = std::sqrt(geom.gunEndVel[0] * geom.gunEndVel[0]
            + geom.gunEndVel[1] * geom.gunEndVel[1] + geom.gunEndVel[2] * geom.gunEndVel[2]) * 0.01f;
        const float peakSpeedMps = (std::max)(startSpd, endSpd);
        if (peakSpeedMps < 1.55f)
            return 0;

        const float gunMid[3] = {
            (geom.gunStart[0] + geom.gunEnd[0]) * 0.5f,
            (geom.gunStart[1] + geom.gunEnd[1]) * 0.5f,
            (geom.gunStart[2] + geom.gunEnd[2]) * 0.5f
        };

        float atkDir[3] = { geom.gunEndVel[0], geom.gunEndVel[1], geom.gunEndVel[2] };
        float dirLen = std::sqrt(atkDir[0] * atkDir[0] + atkDir[1] * atkDir[1] + atkDir[2] * atkDir[2]);
        if (dirLen <= 1e-3f) {
            atkDir[0] = geom.gunEnd[0] - geom.gunStart[0];
            atkDir[1] = geom.gunEnd[1] - geom.gunStart[1];
            atkDir[2] = geom.gunEnd[2] - geom.gunStart[2];
            dirLen = std::sqrt(atkDir[0] * atkDir[0] + atkDir[1] * atkDir[1] + atkDir[2] * atkDir[2]);
        }
        if (dirLen > 1e-4f) {
            const float inv = 1.0f / dirLen;
            atkDir[0] *= inv;
            atkDir[1] *= inv;
            atkDir[2] *= inv;
        } else {
            atkDir[0] = 0.0f;
            atkDir[1] = 0.0f;
            atkDir[2] = 1.0f;
        }

        const unsigned char* sUnitBytes = static_cast<const unsigned char*>(sUnit);
        const unsigned char* weaponBytes = static_cast<const unsigned char*>(weapon);
        const unsigned char* playerBytes = static_cast<const unsigned char*>(player);
        const uint32_t weaponUniqueId = g_hitGetUniqueId(const_cast<unsigned char*>(weaponBytes) + 0x1290, nullptr);
        constexpr float kPadCm = 3.5f;

        for (int line = 0; line < 32 && outCount < maxOutHits; ++line) {
            const unsigned char* entry = sUnitBytes + (line + 1) * 0x20;
            void* unit = *reinterpret_cast<void* const*>(entry + 0x0C);
            for (int iter = 0; iter < 512 && unit && reinterpret_cast<uintptr_t>(unit) >= 0x10000
                && outCount < maxOutHits; ++iter) {
                const unsigned char* ub = static_cast<const unsigned char*>(unit);
                void* nextUnit = *reinterpret_cast<void* const*>(ub + 0x08);
                if (unit == player || unit == weapon) {
                    unit = nextUnit;
                    continue;
                }

                bool onCooldown = false;
                for (int ci = 0; ci < maxCooldowns; ++ci) {
                    if (cooldowns[ci].enemy == unit && (nowMs - cooldowns[ci].lastHitMs) < 350ull) {
                        onCooldown = true;
                        break;
                    }
                }
                if (onCooldown) {
                    unit = nextUnit;
                    continue;
                }

                const float* unitPos = reinterpret_cast<const float*>(ub + 0x30);
                if (IsFinite3(unitPos)) {
                    const float dx = unitPos[0] - gunMid[0];
                    const float dy = unitPos[1] - gunMid[1];
                    const float dz = unitPos[2] - gunMid[2];
                    if (dx * dx + dy * dy + dz * dz > (450.0f * 450.0f)) {
                        unit = nextUnit;
                        continue;
                    }
                }

                if (!IsUObjModelUnit(unit) || IsDoorOrGateUnit(unit)) {
                    unit = nextUnit;
                    continue;
                }

                const unsigned char* cHit = ub + 0x1290;
                uint32_t nodeCount = *reinterpret_cast<const uint32_t*>(cHit + 0x14);
                void* const* nodes = *reinterpret_cast<void* const* const*>(cHit + 0x04);
                if (!nodes || reinterpret_cast<uintptr_t>(nodes) < 0x10000 || nodeCount == 0u) {
                    unit = nextUnit;
                    continue;
                }
                if (nodeCount > 64u)
                    nodeCount = 64u;

                bool hitUnit = false;
                float bestHitPt[3] = {};
                uint32_t bestPrimType = 0u;
                float bestDistCm = 1e9f;

                for (uint32_t ni = 0; ni < nodeCount; ++ni) {
                    const unsigned char* node = static_cast<const unsigned char*>(nodes[ni]);
                    if (!node || reinterpret_cast<uintptr_t>(node) < 0x10000)
                        continue;
                    if (*reinterpret_cast<const uint32_t*>(node + 0xC4) != 1u)
                        continue;
                    if (*reinterpret_cast<const uint32_t*>(node + 0x38) == 0u)
                        continue;
                    void* const* primArr = *reinterpret_cast<void* const* const*>(node + 0x3C);
                    if (!primArr || reinterpret_cast<uintptr_t>(primArr) < 0x10000)
                        continue;
                    const unsigned char* prim = static_cast<const unsigned char*>(primArr[0]);
                    if (!prim || reinterpret_cast<uintptr_t>(prim) < 0x10000)
                        continue;

                    float candPt[3] = {};
                    float candDist = 0.0f;
                    uint32_t candType = 0u;
                    bool got = TestSegVsHitPrim(geom.gunStart, geom.gunEnd, kPadCm, prim, candPt, &candDist, &candType);
                    if (!got && hasSweep) {
                        got = TestSegVsHitPrim(prevEnd, geom.gunEnd, kPadCm, prim, candPt, &candDist, &candType);
                    }
                    if (got && (!hitUnit || candDist < bestDistCm)) {
                        hitUnit = true;
                        bestDistCm = candDist;
                        bestPrimType = candType;
                        std::memcpy(bestHitPt, candPt, sizeof(bestHitPt));
                    }
                }

                if (hitUnit) {
                    void* shell = g_shellAlloc(pool, nullptr);
                    if (shell && reinterpret_cast<uintptr_t>(shell) >= 0x10000) {
                        float segStart[3] = {};
                        float segEnd[3] = {};
                        for (int k = 0; k < 3; ++k) {
                            segStart[k] = bestHitPt[k] - atkDir[k] * 20.0f;
                            segEnd[k] = bestHitPt[k] + atkDir[k] * 20.0f;
                        }
                        g_shellSetSegment(shell, nullptr, segStart, segEnd, 200.0f, player);
                        *reinterpret_cast<uint8_t*>(static_cast<unsigned char*>(shell) + 0x1D10) = 1;
                        g_shellSetWeaponOwner(shell, nullptr, weapon);

                        unsigned char* shellBytes = static_cast<unsigned char*>(shell);
                        void* hitNode = g_hitGetNode(shellBytes + 0x1290, nullptr, 0);
                        if (hitNode && reinterpret_cast<uintptr_t>(hitNode) >= 0x10000) {
                            unsigned char* nodeBytes = static_cast<unsigned char*>(hitNode);
                            *reinterpret_cast<uint32_t*>(nodeBytes + 0xC8) = weaponUniqueId;
                            *reinterpret_cast<uint32_t*>(nodeBytes + 0xCC) = *reinterpret_cast<const uint32_t*>(playerBytes + 0x1358);
                            *reinterpret_cast<uint32_t*>(nodeBytes + 0xD0) = *reinterpret_cast<const uint32_t*>(playerBytes + 0x135C);
                            *reinterpret_cast<void**>(nodeBytes + 0xD4) = shell;
                            *reinterpret_cast<void**>(nodeBytes + 0xD8) = *reinterpret_cast<void* const*>(weaponBytes + 0x129C);
                            *reinterpret_cast<uint32_t*>(nodeBytes + 0xDC) = 0;
                            *reinterpret_cast<uint32_t*>(nodeBytes + 0xE0) = 0;

                            constexpr uint32_t kAtkKnife = 0x01u;
                            g_hitSetAttackId(hitNode, nullptr, kAtkKnife);
                            g_hitSetDamage(hitNode, nullptr, 80);

                            void* info = g_hitNodeGetInfo(hitNode, nullptr);
                            if (info && reinterpret_cast<uintptr_t>(info) >= 0x10000)
                                *reinterpret_cast<uint8_t*>(static_cast<unsigned char*>(info) + 0x3F0) = 1;
                            void* param = *reinterpret_cast<void* const*>(nodeBytes + 0xC0);
                            if (param && reinterpret_cast<uintptr_t>(param) >= 0x10000)
                                *reinterpret_cast<float*>(static_cast<unsigned char*>(param) + 0x3C) = 0.0f;

                            int slot = 0;
                            ULONGLONG oldest = ~0ull;
                            for (int ci = 0; ci < maxCooldowns; ++ci) {
                                if (cooldowns[ci].enemy == unit) {
                                    slot = ci;
                                    break;
                                }
                                if (!cooldowns[ci].enemy || cooldowns[ci].lastHitMs < oldest) {
                                    oldest = cooldowns[ci].lastHitMs;
                                    slot = ci;
                                }
                            }
                            cooldowns[slot].enemy = unit;
                            cooldowns[slot].lastHitMs = nowMs;

                            outHits[outCount].unit = unit;
                            outHits[outCount].dtiName = GetUnitDtiName(unit);
                            outHits[outCount].primType = bestPrimType;
                            outHits[outCount].speed = peakSpeedMps;
                            ++outCount;
                        }
                    }
                }

                unit = nextUnit;
            }
        }
    } __except (EXCEPTION_EXECUTE_HANDLER) {
    }
    return outCount;
}

static void TryGunBashBreakables(const ArmIkPushGeometry& geom, bool swapHands)
{
    if (!g_gunBashReady || !geom.gunValid || CameraRigHook_IsGunMeleeFirstPersonActive())
        return;
    if (!IsFinite3(geom.gunStart) || !IsFinite3(geom.gunEnd)
        || !IsFinite3(geom.gunStartVel) || !IsFinite3(geom.gunEndVel))
        return;

    void* player = nullptr;
    void* weapon = nullptr;
    int weaponId = -1;
    if (!ArmIk_GetLocalPlayerAndWeapon(&player, &weapon, &weaponId))
        return;
    if (IsKnifeWeaponId(weaponId))
        return;

    static bool s_prevValid = false;
    static void* s_prevWeapon = nullptr;
    static ULONGLONG s_prevMs = 0;
    static float s_prevEnd[3] = {};

    const ULONGLONG now = GetTickCount64();
    bool hasSweep = false;
    float prevEnd[3] = {};
    if (s_prevValid && s_prevWeapon == weapon && (now - s_prevMs) <= 120ull) {
        std::memcpy(prevEnd, s_prevEnd, sizeof(prevEnd));
        const float dx = geom.gunEnd[0] - prevEnd[0];
        const float dy = geom.gunEnd[1] - prevEnd[1];
        const float dz = geom.gunEnd[2] - prevEnd[2];
        const float sweepLen = std::sqrt(dx * dx + dy * dy + dz * dz);
        hasSweep = (sweepLen >= 1.0f && sweepLen < 120.0f);
    }
    s_prevValid = true;
    s_prevWeapon = weapon;
    s_prevMs = now;
    std::memcpy(s_prevEnd, geom.gunEnd, sizeof(s_prevEnd));

    static GunBashCooldownEntry s_cooldowns[32] = {};
    constexpr int kMaxBreakableHits = 2;
    BreakableHitPod hits[kMaxBreakableHits] = {};
    const int hitCount = TryGunBashBreakablesLocked(player, weapon, geom, hasSweep, prevEnd, now,
        s_cooldowns, 32, hits, kMaxBreakableHits);
    if (hitCount > 0) {
        g_lastGunWorldImpactMs = now;
        int gunCtrl = swapHands ? (1 - geom.gunHandIdx) : geom.gunHandIdx;
        if (gunCtrl < 0 || gunCtrl > 1)
            gunCtrl = 1;
        XrInput_Pulse(gunCtrl, 0.70f, 0.055f);
        for (int i = 0; i < hitCount; ++i) {
            Log_Printf("HandPhysics: GUN BREAK %s=%p (prim=%u) at %.2f m/s",
                hits[i].dtiName ? hits[i].dtiName : "uObjModel", hits[i].unit,
                static_cast<unsigned>(hits[i].primType), hits[i].speed);
        }
    }
}

static void TryGunWorldImpact(const ArmIkPushGeometry& geom, bool swapHands)
{
    if (!g_worldImpactReady || !geom.gunValid || CameraRigHook_IsGunMeleeFirstPersonActive())
        return;
    if (!IsFinite3(geom.gunStart) || !IsFinite3(geom.gunEnd)
        || !IsFinite3(geom.gunStartVel) || !IsFinite3(geom.gunEndVel))
        return;

    void* player = nullptr;
    void* weapon = nullptr;
    int weaponId = -1;
    if (!ArmIk_GetLocalPlayerAndWeapon(&player, &weapon, &weaponId))
        return;
    if (IsKnifeWeaponId(weaponId))
        return;

    static bool s_prevValid = false;
    static void* s_prevWeapon = nullptr;
    static ULONGLONG s_prevMs = 0;
    static float s_prevEnd[3] = {};
    static bool s_wasEmbedded = false;

    const ULONGLONG now = GetTickCount64();
    if (!s_prevValid || s_prevWeapon != weapon || (now - s_prevMs) > 120ull) {
        s_prevValid = true;
        s_prevWeapon = weapon;
        s_prevMs = now;
        std::memcpy(s_prevEnd, geom.gunEnd, sizeof(s_prevEnd));
        s_wasEmbedded = false;
        return;
    }

    const float prevEnd[3] = { s_prevEnd[0], s_prevEnd[1], s_prevEnd[2] };
    std::memcpy(s_prevEnd, geom.gunEnd, sizeof(s_prevEnd));
    s_prevMs = now;

    const float tipSpeed = std::sqrt(geom.gunEndVel[0] * geom.gunEndVel[0]
        + geom.gunEndVel[1] * geom.gunEndVel[1] + geom.gunEndVel[2] * geom.gunEndVel[2]);
    const float midV[3] = {
        0.5f * (geom.gunStartVel[0] + geom.gunEndVel[0]),
        0.5f * (geom.gunStartVel[1] + geom.gunEndVel[1]),
        0.5f * (geom.gunStartVel[2] + geom.gunEndVel[2])
    };
    const float midSpeed = std::sqrt(midV[0] * midV[0] + midV[1] * midV[1] + midV[2] * midV[2]);
    const float peakSpeed = (std::max)(tipSpeed, midSpeed);
    if (peakSpeed < 135.0f) {
        s_wasEmbedded = false;
        return;
    }

    float hitPos[3] = {}, hitNormal[3] = {}, hitVel[3] = {};
    uint32_t matFlags = 0;
    bool hit = false;

    const float sweepD[3] = {
        geom.gunEnd[0] - prevEnd[0],
        geom.gunEnd[1] - prevEnd[1],
        geom.gunEnd[2] - prevEnd[2]
    };
    const float sweepLen = std::sqrt(sweepD[0] * sweepD[0] + sweepD[1] * sweepD[1] + sweepD[2] * sweepD[2]);
    if (sweepLen >= 1.0f && sweepLen < 120.0f) {
        if (RaycastStageWorld(prevEnd, geom.gunEnd, hitPos, hitNormal, &matFlags)) {
            hit = true;
            std::memcpy(hitVel, geom.gunEndVel, sizeof(hitVel));
        }
    }
    if (!hit) {
        const float barrelD[3] = {
            geom.gunEnd[0] - geom.gunStart[0],
            geom.gunEnd[1] - geom.gunStart[1],
            geom.gunEnd[2] - geom.gunStart[2]
        };
        const float barrelLenSq = barrelD[0] * barrelD[0] + barrelD[1] * barrelD[1] + barrelD[2] * barrelD[2];
        if (barrelLenSq > 4.0f && RaycastStageWorld(geom.gunStart, geom.gunEnd, hitPos, hitNormal, &matFlags)) {
            hit = true;
            float t = ((hitPos[0] - geom.gunStart[0]) * barrelD[0]
                + (hitPos[1] - geom.gunStart[1]) * barrelD[1]
                + (hitPos[2] - geom.gunStart[2]) * barrelD[2]) / barrelLenSq;
            t = std::clamp(t, 0.0f, 1.0f);
            for (int k = 0; k < 3; ++k)
                hitVel[k] = geom.gunStartVel[k] + (geom.gunEndVel[k] - geom.gunStartVel[k]) * t;
        }
    }

    if (!hit) {
        s_wasEmbedded = false;
        return;
    }

    const float vDotN = hitVel[0] * hitNormal[0] + hitVel[1] * hitNormal[1] + hitVel[2] * hitNormal[2];
    if (vDotN >= -35.0f && peakSpeed < 165.0f)
        return;

    const float distPrev = std::sqrt((hitPos[0] - g_lastGunWorldImpactPos[0]) * (hitPos[0] - g_lastGunWorldImpactPos[0])
        + (hitPos[1] - g_lastGunWorldImpactPos[1]) * (hitPos[1] - g_lastGunWorldImpactPos[1])
        + (hitPos[2] - g_lastGunWorldImpactPos[2]) * (hitPos[2] - g_lastGunWorldImpactPos[2]));
    if ((now - g_lastGunWorldImpactMs) < 190ull || (s_wasEmbedded && distPrev < 6.0f))
        return;

    if (SpawnGunWorldImpactVfxAndSe(hitPos, hitNormal, matFlags)) {
        g_lastGunWorldImpactMs = now;
        std::memcpy(g_lastGunWorldImpactPos, hitPos, sizeof(g_lastGunWorldImpactPos));
        s_wasEmbedded = true;
        int gunCtrl = swapHands ? (1 - geom.gunHandIdx) : geom.gunHandIdx;
        if (gunCtrl < 0 || gunCtrl > 1)
            gunCtrl = 1;
        XrInput_Pulse(gunCtrl, 0.55f, 0.045f);
        Log_Printf("HandPhysics: GUN WORLD HIT wid=0x%02X mat=0x%08X spd=%.2f m/s",
            weaponId, static_cast<unsigned>(matFlags), peakSpeed * 0.01f);
    }
}

void __fastcall hkHavokUpdate(void* sHavok, void* edxUnused)
{
    const XrInputSettings settings = XrInput_GetSettings();
    const bool inCutsceneOrTheatre = StereoTest_IsInTheatre()
        || FilterPatch_IsCinemaScopeActive() || FilterPatch_IsMoviePlaying();
    if (sHavok && CameraRigHook_IsVrActive() && !inCutsceneOrTheatre
        && !CameraRigHook_IsCurrentPlayerInThirdPersonAction()) {
        ArmIkPushGeometry geom = {};
        if (ArmIk_GetPushGeometry(geom)) {
            if (settings.handPushObjects || settings.gunBashEnemies) {
                TryGunBashBreakables(geom, settings.swapHands);
            }
            if (g_worldLock && settings.handPushObjects) {
                void* hkpWorld = nullptr;
                DWORD tlsIdx = TLS_OUT_OF_INDEXES;
                if (ReadHavokWorldAndTls(sHavok, &hkpWorld, &tlsIdx) && TlsGetValue(tlsIdx) != nullptr) {
                    UpdateOffHandHeldProp(hkpWorld, geom, settings.swapHands, settings.characterLeftHanded);
                    float pulse[2] = {};
                    bool breakPulse[2] = {};
                    const int skipHandArm = XrInput_IsOffHandWorldGrabHeld()
                        ? (settings.characterLeftHanded ? 1 : 0) : -1;
                    const ULONGLONG nowPush = GetTickCount64();
                    void* skipRb = g_heldProp.active
                        ? g_heldProp.rb
                        : ((nowPush < g_recentReleasedUntilMs) ? g_recentReleasedRb : nullptr);
                    PushHavokObjectsWithHandsAndGun(hkpWorld, geom, settings.swapHands, pulse, breakPulse,
                        skipRb, skipHandArm);
                    static ULONGLONG s_lastPulseMs[2] = {};
                    const ULONGLONG now = GetTickCount64();
                    for (int c = 0; c < 2; ++c) {
                        if (breakPulse[c]) {
                            s_lastPulseMs[c] = now;
                            XrInput_Pulse(c, 0.90f, 0.08f);
                        } else if (pulse[c] > 0.25f && (now - s_lastPulseMs[c] >= 45ull)) {
                            s_lastPulseMs[c] = now;
                            XrInput_Pulse(c, std::clamp(pulse[c] * 0.14f, 0.08f, 0.55f), 0.025f);
                        }
                    }
                }
                TryGunWorldImpact(geom, settings.swapHands);
            } else {
                ClearOffHandHeldProp();
            }
            if (settings.gunBashEnemies) {
                TryGunBashEnemies(geom, settings.swapHands);
            }
        } else {
            ClearOffHandHeldProp();
        }
    } else {
        ClearOffHandHeldProp();
    }
    g_origHavokUpdate(sHavok, edxUnused);
}

static std::atomic<bool> g_disablePartnerCollision{true};
static std::atomic<unsigned long long> s_suppressedCount{0};

static bool IsPlayerUnit(uintptr_t unit, uintptr_t playerVtable0)
{
    if (!unit)
        return false;
    uintptr_t vt = *reinterpret_cast<uintptr_t*>(unit);
    if (!vt)
        return false;
    uintptr_t fn0 = *reinterpret_cast<uintptr_t*>(vt);
    return fn0 == playerVtable0;
}

static uintptr_t ReadNodeUnit(void* node)
{
    if (!node)
        return 0;
    uintptr_t baseAddr = reinterpret_cast<uintptr_t>(node);
    uintptr_t unit = *reinterpret_cast<uintptr_t*>(baseAddr + 0x90);
    if (!unit)
        unit = *reinterpret_cast<uintptr_t*>(baseAddr + 0x30);
    return unit;
}

static bool ArePartnerUnits(uintptr_t unitA, uintptr_t unitB, uintptr_t playerVtable0)
{
    if (!unitA || !unitB || unitA == unitB)
        return false;
    const bool aPlayer = IsPlayerUnit(unitA, playerVtable0);
    const bool bPlayer = IsPlayerUnit(unitB, playerVtable0);
    if (aPlayer && bPlayer)
        return true;
    if (aPlayer) {
        uintptr_t p0 = *reinterpret_cast<uintptr_t*>(unitA + 0x2a74);
        uintptr_t p1 = *reinterpret_cast<uintptr_t*>(unitA + 0x2a7c);
        if (p0 == unitB || p1 == unitB)
            return true;
    }
    if (bPlayer) {
        uintptr_t p0 = *reinterpret_cast<uintptr_t*>(unitB + 0x2a74);
        uintptr_t p1 = *reinterpret_cast<uintptr_t*>(unitB + 0x2a7c);
        if (p0 == unitA || p1 == unitA)
            return true;
    }
    return false;
}

static bool IsPlayerVsPhysicsProp(uintptr_t unitA, uintptr_t unitB, uintptr_t playerVtable0)
{
    if (!unitA || !unitB || unitA == unitB || !CameraRigHook_IsVrActive())
        return false;
    const bool aPlayer = IsPlayerUnit(unitA, playerVtable0);
    const bool bPlayer = IsPlayerUnit(unitB, playerVtable0);
    if (aPlayer == bPlayer)
        return false;
    void* propUnit = reinterpret_cast<void*>(aPlayer ? unitB : unitA);
    return IsPhysicsPropUnit(propUnit);
}

static void __fastcall hkHavokProcessShapeQueries(void* sHavok, void* edxUnused)
{
    const bool inCutsceneOrTheatre = StereoTest_IsInTheatre()
        || FilterPatch_IsCinemaScopeActive() || FilterPatch_IsMoviePlaying()
        || CameraRigHook_IsCurrentPlayerInThirdPersonAction();
    if (!sHavok || !CameraRigHook_IsVrActive() || inCutsceneOrTheatre) {
        g_origHavokProcessShapeQueries(sHavok, edxUnused);
        return;
    }

    static constexpr int kMaxSavedQueries = 128;
    void* saved[kMaxSavedQueries] = {};
    int savedCount = 0;
    int32_t origCount = 0;
    int32_t keptCount = 0;
    void** arr = nullptr;

    __try {
        uint8_t* sh = static_cast<uint8_t*>(sHavok);
        origCount = *reinterpret_cast<const int32_t*>(sh + 0x50);
        arr = *reinterpret_cast<void***>(sh + 0x5C);
        if (arr && reinterpret_cast<uintptr_t>(arr) >= 0x10000 && origCount > 0 && origCount <= 512) {
            const uintptr_t base = g_moduleBase ? g_moduleBase : reinterpret_cast<uintptr_t>(GetModuleHandleA(nullptr));
            const uintptr_t kPlayerVtable0 = base + kOffPlayerVtable0;
            for (int32_t i = 0; i < origCount; ++i) {
                void* entry = arr[i];
                bool skip = false;
                if (entry && reinterpret_cast<uintptr_t>(entry) >= 0x10000) {
                    const uintptr_t ownerUnit = *reinterpret_cast<const uintptr_t*>(
                        static_cast<const unsigned char*>(entry) + 8);
                    if (IsPlayerUnit(ownerUnit, kPlayerVtable0) && savedCount < kMaxSavedQueries)
                        skip = true;
                }
                if (skip)
                    saved[savedCount++] = entry;
                else
                    arr[keptCount++] = entry;
            }
            if (savedCount > 0)
                *reinterpret_cast<int32_t*>(sh + 0x50) = keptCount;
        }
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        savedCount = 0;
    }

    g_origHavokProcessShapeQueries(sHavok, edxUnused);

    if (savedCount > 0 && arr) {
        __try {
            uint8_t* sh = static_cast<uint8_t*>(sHavok);
            for (int i = 0; i < savedCount; ++i)
                arr[keptCount + i] = saved[i];
            *reinterpret_cast<int32_t*>(sh + 0x50) = origCount;
        } __except (EXCEPTION_EXECUTE_HANDLER) {
        }
    }
}

static void __fastcall hkRegisterContact(void* thisNode, void* edxUnused, void* otherNode, void* contactData)
{
    const bool disablePartner = g_disablePartnerCollision.load(std::memory_order_relaxed);
    if ((disablePartner || CameraRigHook_IsVrActive()) && thisNode && otherNode) {
        __try {
            uintptr_t unitA = ReadNodeUnit(thisNode);
            uintptr_t unitB = ReadNodeUnit(otherNode);
            const uintptr_t base = reinterpret_cast<uintptr_t>(GetModuleHandleA(nullptr));
            const uintptr_t kPlayerVtable0 = base + kOffPlayerVtable0;

            if ((disablePartner && ArePartnerUnits(unitA, unitB, kPlayerVtable0))
                || IsPlayerVsPhysicsProp(unitA, unitB, kPlayerVtable0)) {
                unsigned long long c = ++s_suppressedCount;
                if ((c % 300) == 1) {
                    Log_Printf("PartnerCollision: suppressed capsule collision contact (#%llu)", c);
                }
                return;
            }
        }
        __except (EXCEPTION_EXECUTE_HANDLER) {
            // Guard against any invalid pointers during object teardown/transition
        }
    }

    g_origRegisterContact(thisNode, edxUnused, otherNode, contactData);
}

static unsigned char __fastcall hkObjAdjApply(void* thisObjAdj, void* edxUnused, float* pos,
    const float* prevPos, unsigned char useDelta, unsigned char allowY)
{
    const bool disablePartner = g_disablePartnerCollision.load(std::memory_order_relaxed);
    if ((disablePartner || CameraRigHook_IsVrActive()) && thisObjAdj) {
        bool isPlayer = false;
        __try {
            const uintptr_t base = reinterpret_cast<uintptr_t>(GetModuleHandleA(nullptr));
            const uintptr_t kPlayerVtable0 = base + kOffPlayerVtable0;
            uintptr_t objAddr = reinterpret_cast<uintptr_t>(thisObjAdj);
            uintptr_t ownerUnit = *reinterpret_cast<uintptr_t*>(objAddr + 0x90);

            if (IsPlayerUnit(ownerUnit, kPlayerVtable0)) {
                isPlayer = true;
                uintptr_t* nodes = *reinterpret_cast<uintptr_t**>(objAddr + 0x8c);
                uint32_t nodeCount = *reinterpret_cast<uint32_t*>(objAddr + 0x98);
                if (nodes && nodeCount > 0) {
                    if (nodeCount > 16)
                        nodeCount = 16;
                    for (uint32_t n = 0; n < nodeCount; ++n) {
                        uintptr_t node = nodes[n];
                        if (!node)
                            continue;
                        uint32_t cCount = *reinterpret_cast<uint32_t*>(node + 0x2c0);
                        if (cCount == 0)
                            continue;
                        if (cCount > 8)
                            cCount = 8;
                        uint32_t writeIdx = 0;
                        for (uint32_t i = 0; i < cCount; ++i) {
                            uintptr_t entry = node + ((i + 3) << 6);
                            uintptr_t otherUnit = *reinterpret_cast<uintptr_t*>(entry + 0x30);
                            if ((disablePartner && ArePartnerUnits(ownerUnit, otherUnit, kPlayerVtable0))
                                || IsPlayerVsPhysicsProp(ownerUnit, otherUnit, kPlayerVtable0)) {
                                unsigned long long c = ++s_suppressedCount;
                                if ((c % 300) == 1) {
                                    Log_Printf("PartnerCollision: scrubbed residual capsule contact (#%llu)", c);
                                }
                                continue;
                            }
                            if (writeIdx != i) {
                                uintptr_t dstEntry = node + ((writeIdx + 3) << 6);
                                std::memcpy(reinterpret_cast<void*>(dstEntry),
                                    reinterpret_cast<const void*>(entry), 0x40);
                            }
                            ++writeIdx;
                        }
                        if (writeIdx != cCount)
                            *reinterpret_cast<uint32_t*>(node + 0x2c0) = writeIdx;
                    }
                }
            }
        }
        __except (EXCEPTION_EXECUTE_HANDLER) {
            // Guard against teardown/invalid pointers
        }

        if (isPlayer) {
            // Disallow vertical pushout in cObjAdj::Apply for player capsules;
            // all floor/stair/ladder Y positioning comes from cScrAdj::AdjustPos.
            allowY = 0;
        }
    }

    return g_origObjAdjApply(thisObjAdj, edxUnused, pos, prevPos, useDelta, allowY);
}

} // namespace

bool PartnerCollision_GetDisabled()
{
    return g_disablePartnerCollision.load(std::memory_order_relaxed);
}

bool PartnerCollisionPatch_IsOffHandGrabbingProp()
{
    return g_offHandGrabbingProp.load(std::memory_order_acquire);
}

void PartnerCollision_SetDisabled(bool disabled)
{
    g_disablePartnerCollision.store(disabled, std::memory_order_relaxed);
    Log_Printf("PartnerCollision: partner collision disable set to %d", disabled ? 1 : 0);
}

void PartnerCollisionPatch_Install()
{
    const uintptr_t base = reinterpret_cast<uintptr_t>(GetModuleHandleA(nullptr));
    void* target = reinterpret_cast<void*>(base + kOffRegisterContact);

    // Read initial config from re5vr.ini
    char iniPath[MAX_PATH] = "";
    if (GetModuleFileNameA(nullptr, iniPath, MAX_PATH)) {
        char* slash = strrchr(iniPath, '\\');
        if (slash) {
            strcpy_s(slash + 1, MAX_PATH - (slash + 1 - iniPath), "re5vr.ini");
            int val = GetPrivateProfileIntA("VR", "DisablePartnerCollision", 1, iniPath);
            g_disablePartnerCollision.store(val != 0, std::memory_order_relaxed);
        }
    }

    // Prologue check: push ebp / mov ebp,esp / and esp,-16 / sub esp,8
    static const unsigned char kPrologue[] = { 0x55, 0x8B, 0xEC, 0x83, 0xE4, 0xF0, 0x83, 0xEC, 0x08 };
    if (std::memcmp(target, kPrologue, sizeof(kPrologue)) != 0) {
        Log_Printf("PartnerCollisionPatch_Install: prologue mismatch at %p - not hooking", target);
    } else {
        MH_STATUS st = MH_CreateHook(target, reinterpret_cast<void*>(&hkRegisterContact),
            reinterpret_cast<void**>(&g_origRegisterContact));
        if (st != MH_OK && st != MH_ERROR_ALREADY_CREATED) {
            Log_Printf("PartnerCollisionPatch_Install: MH_CreateHook(RegisterContact) failed -> %d",
                static_cast<int>(st));
        } else {
            st = Hooks_IsBatchHookInstall() ? MH_QueueEnableHook(target) : MH_EnableHook(target);
            if (st != MH_OK) {
                Log_Printf("PartnerCollisionPatch_Install: MH_EnableHook(RegisterContact) failed -> %d",
                    static_cast<int>(st));
            } else {
                Log_Printf("PartnerCollisionPatch_Install: hooked cObjAdjTree::Node::RegisterContact at %p (disable=%d)",
                    target, g_disablePartnerCollision.load() ? 1 : 0);
            }
        }
    }

    void* applyTarget = reinterpret_cast<void*>(base + kOffObjAdjApply);
    // Prologue check: push ebp / mov ebp,esp / and esp,-16 / sub esp,0x18
    static const unsigned char kApplyPrologue[] = { 0x55, 0x8B, 0xEC, 0x83, 0xE4, 0xF0, 0x83, 0xEC, 0x18 };
    if (std::memcmp(applyTarget, kApplyPrologue, sizeof(kApplyPrologue)) != 0) {
        Log_Printf("PartnerCollisionPatch_Install: ObjAdj_Apply prologue mismatch at %p - not hooking", applyTarget);
    } else {
        MH_STATUS st = MH_CreateHook(applyTarget, reinterpret_cast<void*>(&hkObjAdjApply),
            reinterpret_cast<void**>(&g_origObjAdjApply));
        if (st != MH_OK && st != MH_ERROR_ALREADY_CREATED) {
            Log_Printf("PartnerCollisionPatch_Install: MH_CreateHook(ObjAdj_Apply) failed -> %d",
                static_cast<int>(st));
        } else {
            st = Hooks_IsBatchHookInstall() ? MH_QueueEnableHook(applyTarget) : MH_EnableHook(applyTarget);
            if (st != MH_OK) {
                Log_Printf("PartnerCollisionPatch_Install: MH_EnableHook(ObjAdj_Apply) failed -> %d",
                    static_cast<int>(st));
            } else {
                Log_Printf("PartnerCollisionPatch_Install: hooked cObjAdj::Apply at %p (allowY=0 for uPlayer)",
                    applyTarget);
            }
        }
    }

    // Havok rigid-body hand & gun pushing for dynamic movable objects in VR
    void* havokUpdateTarget = reinterpret_cast<void*>(base + kOffHavokUpdate);
    void* worldLockTarget = reinterpret_cast<void*>(base + kOffHavokWorldLock);
    void* worldUnlockTarget = reinterpret_cast<void*>(base + kOffHavokWorldUnlock);
    void* entityActivateTarget = reinterpret_cast<void*>(base + kOffHavokEntityActivate);
    static const unsigned char kHavokUpdatePrologue[] = {
        0x56, 0x8B, 0xF1, 0x83, 0x7E, 0x24, 0x00, 0x74, 0x53
    };
    static const unsigned char kLockPrologue[] = {
        0x8B, 0x89, 0xAC, 0x00, 0x00, 0x00
    };
    static const unsigned char kUnlockPrologue[] = {
        0x8B, 0x81, 0xAC, 0x00, 0x00, 0x00, 0x83, 0xC9, 0xFF
    };
    static const unsigned char kActivatePrologue[] = {
        0x51, 0x56, 0x8B, 0xF1, 0x8B, 0x8E, 0xB8, 0x00, 0x00, 0x00
    };
    if (std::memcmp(havokUpdateTarget, kHavokUpdatePrologue, sizeof(kHavokUpdatePrologue)) != 0
        || std::memcmp(worldLockTarget, kLockPrologue, sizeof(kLockPrologue)) != 0
        || std::memcmp(worldUnlockTarget, kUnlockPrologue, sizeof(kUnlockPrologue)) != 0
        || std::memcmp(entityActivateTarget, kActivatePrologue, sizeof(kActivatePrologue)) != 0) {
        Log_Printf("PartnerCollisionPatch_Install: Havok prologue mismatch - hand/gun object push disabled");
    } else {
        g_moduleBase = base;
        g_pHavokTlsIndex = reinterpret_cast<const DWORD*>(base + kOffHavokTlsSlot);
        g_worldLock = reinterpret_cast<HavokWorldLock_t>(worldLockTarget);
        g_worldUnlock = reinterpret_cast<HavokWorldUnlock_t>(worldUnlockTarget);
        g_entityActivate = reinterpret_cast<HavokEntityActivate_t>(entityActivateTarget);
        g_havokBaseHit = reinterpret_cast<UOmBreakHit_t>(base + kOffUOmHavokBaseHit);
        MH_STATUS st = MH_CreateHook(havokUpdateTarget, reinterpret_cast<void*>(&hkHavokUpdate),
            reinterpret_cast<void**>(&g_origHavokUpdate));
        if (st == MH_OK || st == MH_ERROR_ALREADY_CREATED)
            st = Hooks_IsBatchHookInstall() ? MH_QueueEnableHook(havokUpdateTarget) : MH_EnableHook(havokUpdateTarget);
        Log_Printf("PartnerCollisionPatch_Install: hooked sHavok::update for VR hand/gun object pushing -> %d",
            static_cast<int>(st));

        void* shapeQueriesTarget = reinterpret_cast<void*>(base + kOffHavokProcessShapeQueries);
        static const unsigned char kShapeQueriesPro[] = {
            0x55, 0x8B, 0xEC, 0x83, 0xE4, 0xF0, 0x81, 0xEC, 0x94, 0x06, 0x00, 0x00
        };
        if (std::memcmp(shapeQueriesTarget, kShapeQueriesPro, sizeof(kShapeQueriesPro)) == 0) {
            MH_STATUS stSq = MH_CreateHook(shapeQueriesTarget, reinterpret_cast<void*>(&hkHavokProcessShapeQueries),
                reinterpret_cast<void**>(&g_origHavokProcessShapeQueries));
            if (stSq == MH_OK || stSq == MH_ERROR_ALREADY_CREATED)
                stSq = Hooks_IsBatchHookInstall() ? MH_QueueEnableHook(shapeQueriesTarget) : MH_EnableHook(shapeQueriesTarget);
            Log_Printf("PartnerCollisionPatch_Install: hooked sHavok::processShapeQueries (suppress player prop capsule push) -> %d",
                static_cast<int>(stSq));
        } else {
            Log_Printf("PartnerCollisionPatch_Install: sHavok::processShapeQueries prologue mismatch - skipped");
        }

        // Freeform gun melee on NPCs (uEnemy) via uWpShellCommon / cHit pipeline
        const unsigned char* shellAllocTarget = reinterpret_cast<const unsigned char*>(base + kOffShellAlloc);
        const unsigned char* shellSetSegTarget = reinterpret_cast<const unsigned char*>(base + kOffShellSetSegment);
        const unsigned char* shellSetOwnerTarget = reinterpret_cast<const unsigned char*>(base + kOffShellSetWeaponOwner);
        const unsigned char* hitGetNodeTarget = reinterpret_cast<const unsigned char*>(base + kOffHitGetNode);
        const unsigned char* hitGetUidTarget = reinterpret_cast<const unsigned char*>(base + kOffHitGetUniqueId);
        const unsigned char* hitSetAtkTarget = reinterpret_cast<const unsigned char*>(base + kOffHitSetAttackId);
        const unsigned char* hitSetDmgTarget = reinterpret_cast<const unsigned char*>(base + kOffHitSetDamage);
        const unsigned char* hitGetInfoTarget = reinterpret_cast<const unsigned char*>(base + kOffHitNodeGetInfo);

        static const unsigned char kShellAllocPro[] = { 0x55, 0x57, 0x8B, 0xF9, 0x33, 0xED, 0x80, 0x7F };
        static const unsigned char kShellSetSegPro[] = { 0x55, 0x8B, 0xEC, 0x83, 0xE4, 0xF0, 0x8B, 0x45 };
        static const unsigned char kShellSetOwnerPro[] = { 0x56, 0x57, 0x8B, 0x7C, 0x24, 0x0C, 0x85, 0xFF };
        static const unsigned char kHitGetNodePro[] = { 0x8B, 0x44, 0x24, 0x04, 0x3B, 0x41, 0x14, 0x72 };
        static const unsigned char kHitSetAtkPro[] = { 0x56, 0x8B, 0xF1, 0x83, 0xBE, 0xC4, 0x00, 0x00 };
        static const unsigned char kHitSetDmgPro[] = { 0x83, 0xB9, 0xC4, 0x00, 0x00, 0x00, 0x00, 0x75 };
        static const unsigned char kHitGetInfoPro[] = { 0x8B, 0x81, 0xC4, 0x00, 0x00, 0x00, 0x85, 0xC0 };

        const bool uidOk = (hitGetUidTarget[0] == 0x56 && hitGetUidTarget[1] == 0x68
            && hitGetUidTarget[6] == 0xFF && hitGetUidTarget[7] == 0x15);
        if (std::memcmp(shellAllocTarget, kShellAllocPro, sizeof(kShellAllocPro)) == 0
            && std::memcmp(shellSetSegTarget, kShellSetSegPro, sizeof(kShellSetSegPro)) == 0
            && std::memcmp(shellSetOwnerTarget, kShellSetOwnerPro, sizeof(kShellSetOwnerPro)) == 0
            && std::memcmp(hitGetNodeTarget, kHitGetNodePro, sizeof(kHitGetNodePro)) == 0
            && uidOk
            && std::memcmp(hitSetAtkTarget, kHitSetAtkPro, sizeof(kHitSetAtkPro)) == 0
            && std::memcmp(hitSetDmgTarget, kHitSetDmgPro, sizeof(kHitSetDmgPro)) == 0
            && std::memcmp(hitGetInfoTarget, kHitGetInfoPro, sizeof(kHitGetInfoPro)) == 0) {
            g_shellAlloc = reinterpret_cast<ShellAlloc_t>(const_cast<unsigned char*>(shellAllocTarget));
            g_shellSetSegment = reinterpret_cast<ShellSetSegment_t>(const_cast<unsigned char*>(shellSetSegTarget));
            g_shellSetWeaponOwner = reinterpret_cast<ShellSetWeaponOwner_t>(const_cast<unsigned char*>(shellSetOwnerTarget));
            g_hitGetNode = reinterpret_cast<HitGetNode_t>(const_cast<unsigned char*>(hitGetNodeTarget));
            g_hitGetUniqueId = reinterpret_cast<HitGetUniqueId_t>(const_cast<unsigned char*>(hitGetUidTarget));
            g_hitSetAttackId = reinterpret_cast<HitSetAttackId_t>(const_cast<unsigned char*>(hitSetAtkTarget));
            g_hitSetDamage = reinterpret_cast<HitSetDamage_t>(const_cast<unsigned char*>(hitSetDmgTarget));
            g_hitNodeGetInfo = reinterpret_cast<HitNodeGetInfo_t>(const_cast<unsigned char*>(hitGetInfoTarget));
            g_gunBashReady = true;
            Log_Printf("PartnerCollisionPatch_Install: freeform gun melee on enemies enabled (cHit/uWpShellCommon)");
        } else {
            Log_Printf("PartnerCollisionPatch_Install: cHit/uWpShellCommon prologue mismatch - freeform gun melee disabled");
        }

        // Gun world-object impact smoke + material clunk sound (sScr::rayCast + cr0038 + sMatSe 0x0F)
        const unsigned char* filterCtorTarget = reinterpret_cast<const unsigned char*>(base + kOffScrFilterCtor);
        const unsigned char* filterDtorTarget = reinterpret_cast<const unsigned char*>(base + kOffScrFilterDtor);
        const unsigned char* rayCastTarget = reinterpret_cast<const unsigned char*>(base + kOffScrRayCast);
        const unsigned char* rayCbTarget = reinterpret_cast<const unsigned char*>(base + kOffScrRayCallback);
        const unsigned char* spawnEffTarget = reinterpret_cast<const unsigned char*>(base + kOffSpawnStageEff);
        const unsigned char* playMatSeTarget = reinterpret_cast<const unsigned char*>(base + kOffPlayMaterialSe);

        static const unsigned char kFilterCtorPro[] = { 0x8B, 0x44, 0x24, 0x04, 0x53, 0x57, 0x8B, 0xF9 };
        static const unsigned char kFilterDtorPro[] = { 0x56, 0x8B, 0xF1, 0x8B, 0x46, 0x60, 0x57, 0x33 };
        static const unsigned char kRayCastPro[]    = { 0x55, 0x8B, 0xEC, 0x83, 0xE4, 0xF8, 0x83, 0xEC };
        static const unsigned char kRayCbPro[]      = { 0x8B, 0x54, 0x24, 0x04, 0x83, 0x3A, 0xFF, 0x74 };
        static const unsigned char kSpawnEffPro[]   = { 0x51, 0x53, 0x55, 0x8B, 0x6C, 0x24, 0x10, 0x57 };
        static const unsigned char kPlayMatSePro[]  = { 0x51, 0x53, 0x55, 0x8B, 0x6C, 0x24, 0x14, 0x8B };

        if (std::memcmp(filterCtorTarget, kFilterCtorPro, sizeof(kFilterCtorPro)) == 0
            && std::memcmp(filterDtorTarget, kFilterDtorPro, sizeof(kFilterDtorPro)) == 0
            && std::memcmp(rayCastTarget, kRayCastPro, sizeof(kRayCastPro)) == 0
            && std::memcmp(rayCbTarget, kRayCbPro, sizeof(kRayCbPro)) == 0
            && std::memcmp(spawnEffTarget, kSpawnEffPro, sizeof(kSpawnEffPro)) == 0
            && std::memcmp(playMatSeTarget, kPlayMatSePro, sizeof(kPlayMatSePro)) == 0) {
            g_scrFilterCtor = reinterpret_cast<ScrFilterCtor_t>(const_cast<unsigned char*>(filterCtorTarget));
            g_scrFilterDtor = reinterpret_cast<ScrFilterDtor_t>(const_cast<unsigned char*>(filterDtorTarget));
            g_scrRayCast = reinterpret_cast<ScrRayCast_t>(const_cast<unsigned char*>(rayCastTarget));
            g_spawnStageEff = reinterpret_cast<SpawnStageEff_t>(const_cast<unsigned char*>(spawnEffTarget));
            g_playMaterialSe = reinterpret_cast<PlayMaterialSe_t>(const_cast<unsigned char*>(playMatSeTarget));
            g_worldImpactReady = true;
            Log_Printf("PartnerCollisionPatch_Install: gun world-object impact smoke & clunk sound enabled");
        } else {
            Log_Printf("PartnerCollisionPatch_Install: stage impact prologue mismatch - gun world impact VFX/SE disabled");
        }
    }
}
