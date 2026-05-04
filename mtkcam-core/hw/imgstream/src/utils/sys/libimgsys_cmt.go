package LibImgsysTop

import (
	"android/soong/android"
	"android/soong/cc"
	"github.com/google/blueprint/proptools"
	"android/soong/mgvimtkcam/mediatek"
	"strings"
)

func init() {
	android.RegisterModuleType("mtk_libimgsyscmt_library_shared",mtkLibImgsysCMTLibraryFactory)
}

type props struct {
	Enabled			*bool
	Srcs			[]string
	Cflags			[]string
	Include_dirs		[]string
	Header_libs		[]string
	Shared_libs		[]string
	Static_libs		[]string
	Export_include_dirs	[]string

	Target struct {
		Android struct {
			Enabled			*bool
			Srcs			[]string
			Cflags			[]string
			Include_dirs		[]string
			Header_libs		[]string
			Shared_libs		[]string
			Static_libs		[]string
			Export_include_dirs	[]string
		}
		Linux_glibc struct {
			Enabled			*bool
			Srcs			[]string
			Cflags			[]string
			Include_dirs		[]string
			Header_libs		[]string
			Shared_libs		[]string
			Static_libs		[]string
			Export_include_dirs	[]string
		}
	}
}

type MtkcamProperties struct {
	// for some special proprietary

}


type LibraryProperties struct {
	Enabled			      *bool
	Srcs                  []string
	Cflags                []string
	Shared_libs           []string
	Static_libs           []string
	Header_libs           []string
	Local_include_dirs    []string
	Export_include_dirs   []string
	Relative_install_path *string
	Proprietary           *bool
	Owner                 *string
}

type MtkcamSharedLibrary struct {
	android.ModuleBase

// this struct can be set special proprietary
	MtkcamProperties MtkcamProperties
	LibProperties  LibraryProperties
}

func mtkLibImgsysCMTLibraryFactory() android.Module {
  //module := &mtkcam.MtkcamSharedLibrary{}
  module := &MtkcamSharedLibrary{}
  module.AddProperties(
    &module.MtkcamProperties,
    &module.LibProperties,
  )
  android.InitAndroidModule(module)
  android.AddLoadHook(module, func(ctx android.LoadHookContext) { mtkLibImgsysCMTLoadHook(ctx, module) })

  return module
}

func mtkLibImgsysCMTLoadHook(ctx android.LoadHookContext, module *MtkcamSharedLibrary) {
	stem := module.BaseModuleName()
    vars := ctx.Config().VendorConfig("mtkPlugin")
    mtkcam_platform_group := vars.String("MTKCAM_PLATFORM_GROUP")
    platforms := strings.Fields(mtkcam_platform_group)
    for _,platform := range platforms{
        mtkcampluginvar := "mtkcamPlugin."+ platform
        mtkcamvars := ctx.Config().VendorConfig(mtkcampluginvar)
        targetBoardPlatform := mtkcamvars.String("MTKCAM_TARGET_BOARD_PLATFORM")
        if targetBoardPlatform == "" || targetBoardPlatform == "mt6893" || targetBoardPlatform == "mt6853" || targetBoardPlatform == "mt6855" || targetBoardPlatform == "mt6835" {
          continue
        }
        //p := &props{}
        ccProps := struct{
	  		Enabled			*bool
	          Srcs			[]string
	          Cflags			[]string
	          Include_dirs		[]string
	          Header_libs		[]string
	          Shared_libs		[]string
	          Static_libs		[]string
	          Local_include_dirs    []string
	          Export_include_dirs	[]string
	          Relative_install_path *string
	          Proprietary           *bool
	          Owner                 *string
	          Name                  *string
	          Stem                  *string
	    }{}

	     ccProps.Srcs = []string{
	  			"cthread.c",
          "cmutex.c",
	  		}
  		module.LibProperties.Header_libs = append(module.LibProperties.Header_libs,
				"libimgsys_commheader",
				"libimgsys_cmtheader")
		module.LibProperties.Shared_libs = append(module.LibProperties.Shared_libs,
	    	"libutils",
	    	"libcutils",
	    	"liblog",
	    	"libc++")
		ccProps.Local_include_dirs = module.LibProperties.Local_include_dirs
        ccProps.Relative_install_path = proptools.StringPtr(platform)
        ccProps.Proprietary = module.LibProperties.Proprietary

        ccProps.Owner = module.LibProperties.Owner
        name := stem + "." + platform
        for _,v := range module.LibProperties.Header_libs {
		  	if inList(v, mtkcam.MtkcamModulelist()) {
		  		vPlatform := v + "." + platform
		  		ccProps.Header_libs = append(ccProps.Header_libs,vPlatform)
		  	} else {
		  		ccProps.Header_libs = append(ccProps.Header_libs,v)
		  	}
	    }

	    for _,v := range module.LibProperties.Shared_libs {
	  		if inList(v, mtkcam.MtkcamModulelist()) {
	  			vPlatform := v + "." + platform
	  			ccProps.Shared_libs = append(ccProps.Shared_libs,vPlatform)
	  		} else {
	  			ccProps.Shared_libs = append(ccProps.Shared_libs,v)
	  		}
	    }

		switch targetBoardPlatform {
			case "mt8195":
				ccProps.Enabled = proptools.BoolPtr(true)
				ccProps.Cflags = append(ccProps.Cflags, "-D" + targetBoardPlatform)
			case "mt6983":
				ccProps.Enabled = proptools.BoolPtr(true)
				ccProps.Cflags = append(ccProps.Cflags, "-D" + targetBoardPlatform)
			case "mt6879":
				ccProps.Enabled = proptools.BoolPtr(true)
				ccProps.Cflags = append(ccProps.Cflags, "-D" + targetBoardPlatform)
			case "mt6895":
				ccProps.Enabled = proptools.BoolPtr(true)
				ccProps.Cflags = append(ccProps.Cflags, "-D" + targetBoardPlatform)
			default:
				ccProps.Enabled = proptools.BoolPtr(false)
		}
		ccProps.Name = proptools.StringPtr(name)
        ccProps.Stem = proptools.StringPtr(stem)
        ctx.CreateModule(cc.LibrarySharedFactory, &ccProps)
		//ctx.AppendProperties(p)
	}
}

func (m *MtkcamSharedLibrary) GenerateAndroidBuildActions(ctx android.ModuleContext) {
}

func inList(s string, list []string) bool {
	for _, l := range list {
		if l == s {
			return true
		}
	}
	return false
}

