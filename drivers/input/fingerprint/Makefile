#
# Makefile for all kinds of Fingerprint
#

# begin, prize-pengguangyi-20190119, add for goodix gf5118m fp
# end, prize-pengguangyi-20190119, add for goodix gf5118m fp
# prize-add-pengzhipeng-20191105 end
obj-$(CONFIG_MTK_FINGERPRINT_SUNWAVECORP) += sunwave_driver_all_in_one/
obj-$(CONFIG_FT9362_FINGERPRINT) += focaltech/
obj-$(CONFIG_FT9362_FINGERPRINT_TEE) += focaltech_tee/
# prize-add-pengzhipeng-20191105-end
# prize-add-xuxiaoming-20200112-start
# prize-add-xuxiaoming-20200112-end

#prize added by huarui, add fp driver, 20190327-start
#prize added by huarui, add fp driver, 20190327-end


#prize add by lipengpeng 20200628 start
obj-$(CONFIG_CHIPONE_FINGERPRINT_TEE) += chipone_tee/
#prize add by lipengpeng 20200628 end

#prize add by tangcong 20200715 start
#prize add by tangcong 20200715 end
#prize add by wangyongsheng 20210204 start
obj-$(CONFIG_CDFINGER_REE) += cdfinger_ree/
#prize add by wangyongsheng 20210204 end
#prize add by wangyongsheng 20210327 start
obj-$(CONFIG_MICROARRAY_FP) += microarray_fp/
#prize add by wangyongsheng 20210327 end
#prize add by lipengpeng  20210323 start 
obj-$(CONFIG_MTK_FINGERPRINT_FORTSENSE) += fortsense_driver_all_in_one/
#prize add by lipengpeng  20210323 end 
FINGERPRINT_LISTS := $(subst ",,$(CONFIG_MTK_FINGERPRINT_SUPPORT_LIST))
obj-y += $(foreach FINGERPRINT,$(FINGERPRINT_LISTS),$(FINGERPRINT)/)

obj-$(CONFIG_MTK_FINGERPRINT_FORTSENSE_REAL_REE) += fortsense_real_ree/